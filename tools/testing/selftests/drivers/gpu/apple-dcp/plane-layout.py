#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the real Apple plane check/update with synthetic framebuffer objects.

The format descriptors, block helpers, surface structs and plane functions are
extracted from public kernel sources. GEM objects contain sizes, not DMA memory;
DRM atomic/clipping and device logging are stand-ins. This tests layout admission
and emitted geometry, not firmware packing, GPU rendering or DMA execution.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

from common import block

FORMATS = ('XRGB8888', 'XRGB2101010', 'ABGR16161616F', 'NV12', 'NV16',
           'NV24', 'P010', 'P210', 'P030', 'P230')


def read(root, name, ref=None):
    if ref:
        return subprocess.check_output(['git', '-C', str(root), 'show', ref + ':' + name], text=True)
    path = root / name
    if path.exists():
        return path.read_text()
    return subprocess.check_output(['git', '-C', str(root), 'show', 'HEAD:' + name], text=True)


def unit(root, ref=None, mutation=None, callback_ref=None):
    plane = read(root, 'drivers/gpu/drm/apple/plane.c', ref)
    if callback_ref:
        old = read(root, 'drivers/gpu/drm/apple/plane.c', callback_ref)
        marker = 'static bool apple_plane_format_mod_supported('
        plane = plane.replace(block(plane, marker), block(old, marker), 1)
    if mutation:
        before, after = MUTATIONS[mutation]
        pattern = r'\s+'.join(re.escape(word) for word in before.split())
        if mutation.startswith('scale-header-'):
            scale_header_mut = True
        else:
            plane, count = re.subn(pattern, lambda match: after, plane)
            if count != 1:
                raise RuntimeError(mutation + ': NOT_APPLIED')
            scale_header_mut = False
    else:
        scale_header_mut = False
    fourcc = read(root, 'drivers/gpu/drm/drm_fourcc.c', ref)
    header = read(root, 'include/drm/drm_fourcc.h', ref)
    uapi = read(root, 'include/uapi/drm/drm_fourcc.h', ref)
    surface = read(root, 'drivers/gpu/drm/apple/iomfb_plane.h', ref)
    plane_header = read(root, 'drivers/gpu/drm/apple/plane.h', ref)
    plane_core = read(root, 'drivers/gpu/drm/drm_plane.c', ref)
    rect_core = read(root, 'drivers/gpu/drm/drm_rect.c', ref)
    dma_header = read(root, 'include/drm/drm_fb_dma_helper.h', ref)
    has_scaling = 'static int apple_plane_check_scaled(' in plane
    scale_header = read(root, 'drivers/gpu/drm/apple/dcp-scale.h', ref) if has_scaling else ''
    if scale_header_mut:
        before, after = MUTATIONS[mutation]
        pattern = r'\s+'.join(re.escape(word) for word in before.split())
        scale_header, count = re.subn(pattern, lambda match: after, scale_header)
        if count != 1:
            raise RuntimeError(mutation + ': NOT_APPLIED')
    prefix = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
typedef int32_t s32;
#define U16_MAX UINT16_MAX
#define U32_MAX UINT32_MAX
#define U64_MAX UINT64_MAX
#define BIT(n) (1UL << (n))
#define __packed __attribute__((packed))
#define check_mul_overflow(a,b,c) __builtin_mul_overflow((a),(b),(c))
#define check_add_overflow(a,b,c) __builtin_add_overflow((a),(b),(c))
#define DIV_ROUND_UP(n,d) (((n)+(d)-1)/(d))
#define DIV_ROUND_UP_ULL(n,d) (((u64)(n)+(d)-1)/(d))
static inline u64 div64_u64(u64 dividend, u64 divisor) { return dividend / divisor; }
static inline u64 div_u64(u64 dividend, u32 divisor) { return dividend / divisor; }
#define ALIGN(n,a) (((n)+(a)-1)&~((a)-1))
#define IS_ALIGNED(x,a) (((x)&((a)-1))==0)
#define max(a,b) ((a)>(b)?(a):(b))
#define DRM_MODE_SCALE_NONE 0
#define DRM_MODE_SCALE_FULLSCREEN 1
#define DRM_MODE_SCALE_CENTER 2
#define DRM_MODE_SCALE_ASPECT 3
#define DRM_MODE_TYPE_DRIVER (1 << 6)
#define READ_ONCE(x) (x)
#define roundup_pow_of_two(n) ((n) == 1 ? 1UL : 1UL << (64-__builtin_clzl((unsigned long)(n)-1)))
#define fourcc_code(a,b,c,d) ((u32)(a)|((u32)(b)<<8)|((u32)(c)<<16)|((u32)(d)<<24))
#define DRM_FORMAT_MAX_PLANES 4
#define DRM_FORMAT_MOD_INVALID UINT64_MAX
#define DRM_FORMAT_MOD_LINEAR 0
#define DRM_FORMAT_MOD_APPLE_INTERCHANGE 3
#define pr_warn(...) ((void)0)
#define dev_err_once(...) ((void)0)
#define dev_err_ratelimited(...) ((void)0)
#define IS_ERR(p) false
#define PTR_ERR(p) (-EINVAL)
static int warnings;
#define WARN_ON_ONCE(x) ({ bool _x = !!(x); warnings += _x; _x; })
#define WARN_ON(x) WARN_ON_ONCE(x)
#define container_of(p,t,m) ((t *)((char *)(p)-offsetof(t,m)))
'''
    prefix += '\n'.join(line for line in uapi.splitlines()
                        if re.match(r'#define DRM_FORMAT_\w+\s+fourcc_code\(', line)) + '\n'
    prefix += block(header, 'struct drm_format_info {') + ';\n'
    prefix += '\n'.join(block(fourcc, name) for name in (
        'unsigned int drm_format_info_block_width(',
        'unsigned int drm_format_info_block_height(',
        'unsigned int drm_format_info_bpp(')) + '\n'
    prefix += '\n'.join('static inline ' + block(header, name) for name in (
        'int drm_format_info_plane_width(', 'int drm_format_info_plane_height(')) + '\n'
    for name in FORMATS:
        row = re.search(r'\{\s*\.format\s*=\s*DRM_FORMAT_' + name + r'\s*,', fourcc)
        prefix += 'static const struct drm_format_info fmt_' + name + ' = ' + block(fourcc, row.start()) + ';\n'
    prefix += 'static inline const struct drm_format_info *drm_format_info(u32 format) {\n'
    for name in FORMATS:
        prefix += 'if (format == DRM_FORMAT_' + name + ') return &fmt_' + name + ';\n'
    prefix += 'return NULL; }\n'
    prefix += '\n'.join(line for line in surface.splitlines() if not line.startswith('#include'))
    prefix += r'''
struct drm_gem_object { size_t size; };
struct drm_gem_dma_object { struct drm_gem_object base; u64 dma_addr; };
struct drm_framebuffer { const struct drm_format_info *format; u32 width,height,pitches[4],offsets[4];u64 modifier;struct drm_gem_object *obj[4]; };
struct drm_mode_fb_cmd2 { u32 fb_id,width,height,pixel_format,flags,handles[4],pitches[4],offsets[4]; u64 modifier[4]; };
struct drm_rect { int x1,y1,x2,y2; };
enum drm_color_range { DRM_COLOR_YCBCR_LIMITED_RANGE, DRM_COLOR_YCBCR_FULL_RANGE };
enum drm_color_encoding { DRM_COLOR_YCBCR_BT601, DRM_COLOR_YCBCR_BT709, DRM_COLOR_YCBCR_BT2020 };
#define DRM_MODE_BLEND_PREMULTI 0
#define DRM_MODE_BLEND_COVERAGE 1
struct drm_display_mode { int clock,hdisplay,hsync_start,hsync_end,htotal,vdisplay,vsync_start,vsync_end,vtotal,vscan,width_mm,height_mm; unsigned int type,flags; };
struct drm_crtc_state { struct drm_display_mode mode, adjusted_mode; bool vrr_enabled; };
struct drm_plane_state { u32 rotation,src_x,src_y,src_w,src_h; int crtc_x,crtc_y,crtc_w,crtc_h; void *crtc; bool visible; struct drm_framebuffer *fb; struct drm_rect src,dst; enum drm_color_range color_range; enum drm_color_encoding color_encoding; u16 alpha,pixel_blend_mode; };
struct drm_plane;
struct drm_plane_funcs { bool (*format_mod_supported)(struct drm_plane *,u32,u64); };
struct drm_plane { int type; struct { u32 id; } base;struct drm_plane_state *state;u32 *format_types;unsigned int format_count;u64 *modifiers;unsigned int modifier_count;const struct drm_plane_funcs *funcs; };
struct drm_atomic_commit { struct { void *dev; } *dev; };
'''
    prefix += block(plane_header, 'struct apple_plane_state {') + ';\n'
    prefix += block(plane_header, 'struct apple_plane {') + ';\n'
    # Older drivers made the capture indicator a plane of its own.
    prefix += '#define HAS_PLANE_INDICATOR %d\n' % ('indicator' in block(plane_header, 'struct apple_plane {'))
    prefix += '#define to_apple_plane(x) container_of(x, struct apple_plane, base)\n'
    prefix += r'''
/* Layout controls use the legacy DCP; ext26 admission has its own suite. */
#define DRM_PLANE_TYPE_PRIMARY 1
#define DRM_MODE_ROTATE_0 1
struct platform_device { int unused; };
struct apple_dcp { bool external_h17p; };
struct apple_crtc { struct platform_device *dcp; };
static struct platform_device host_dcp_pdev;
static struct apple_dcp host_dcp_inst;
static struct apple_crtc host_crtc;
static bool host_scaling_enabled;
static unsigned int host_scaling_mode = DRM_MODE_SCALE_ASPECT;
static struct apple_crtc *to_apple_crtc(void *crtc) { return &host_crtc; }
static struct apple_dcp *platform_get_drvdata(struct platform_device *pdev) { return pdev == &host_dcp_pdev ? &host_dcp_inst : NULL; }
static bool dcp_is_external_h17p(const struct apple_dcp *dcp) { return dcp->external_h17p; }
static bool dcp_is_ext26(struct apple_dcp *dcp) { return false; }
static bool iomfb_ext26_backing_fresh(struct apple_dcp *dcp,struct drm_framebuffer *fb) { return true; }
#define to_apple_plane_state(p) container_of(p,struct apple_plane_state,base)
static struct drm_crtc_state crtc_state = { .mode = { .hdisplay = 3840, .vdisplay = 2160 } };
static struct drm_plane_state old_plane_state;
/* The DCP surface of the plane under test carries element geometry. */
static bool host_element_geometry;
static bool apple_plane_element_geometry(void *crtc) { return host_element_geometry; }
enum dcp_ind_plane_action { DCP_IND_PLANE_PASS, DCP_IND_PLANE_RESTORE, DCP_IND_PLANE_REJECT };
static const int dcp_indicator_fb_funcs __attribute__((unused));
static enum dcp_ind_plane_action dcp_ind_plane_check(struct drm_plane_state *o,struct drm_plane_state *n,struct drm_crtc_state *c,bool own,const void *funcs) { return DCP_IND_PLANE_PASS; }
static int drm_atomic_set_crtc_for_plane(struct drm_plane_state *s,void *crtc) { abort(); }
static void drm_atomic_set_fb_for_plane(struct drm_plane_state *s,struct drm_framebuffer *fb) { abort(); }
static struct drm_plane_state *drm_atomic_get_old_plane_state(struct drm_atomic_commit *c,struct drm_plane *p) { return &old_plane_state; }
static struct drm_crtc_state *drm_atomic_get_new_crtc_state(struct drm_atomic_commit *c,void *crtc) { return &crtc_state; }
static struct drm_plane_state *drm_atomic_get_new_plane_state(struct drm_atomic_commit *c,struct drm_plane *p) { return p->state; }
static struct drm_crtc_state *drm_atomic_get_crtc_state(struct drm_atomic_commit *c,void *crtc) { return &crtc_state; }
static int drm_rect_width(const struct drm_rect *r) { return r->x2-r->x1; }
static int drm_rect_height(const struct drm_rect *r) { return r->y2-r->y1; }
static void drm_rect_fp_to_int(struct drm_rect *dst,const struct drm_rect *src) {
 dst->x1 = src->x1 >> 16;
 dst->y1 = src->y1 >> 16;
 dst->x2 = dst->x1 + (drm_rect_width(src) >> 16);
 dst->y2 = dst->y1 + (drm_rect_height(src) >> 16);
}
#define DRM_PLANE_NO_SCALING (1 << 16)
#define FRAC_16_16(mult,div) (((mult)<<16)/(div))
'''
    for name in ('static int drm_calc_scale(',
                 'int drm_rect_calc_hscale(',
                 'int drm_rect_calc_vscale('):
        prefix += block(rect_core, name) + '\n'
    prefix += '#define HAS_NATIVE_INDICATOR %d\n' % ('dcp_indicator_check_plane(' in plane)
    prefix += r'''
#if HAS_NATIVE_INDICATOR
static unsigned int host_indicator_checks;
static int dcp_indicator_check_plane(struct apple_dcp *dcp, struct drm_plane_state *state,
                                     struct drm_crtc_state *crtc, bool start)
{
    assert(dcp == &host_dcp_inst && !start);
    host_indicator_checks++;
    state->crtc_x = (crtc->adjusted_mode.hdisplay - state->fb->width) / 2;
    state->crtc_y = 0;
    state->dst = (struct drm_rect){state->crtc_x, 0, state->crtc_x + state->fb->width,
                                  state->fb->height};
    state->visible = true;
    return 0;
}
#endif
static int last_min_scale, last_max_scale;
static bool last_can_position;
static int drm_atomic_helper_check_plane_state(struct drm_plane_state *s,struct drm_crtc_state *c,int min,int max,bool pos,bool disable) {
 int hscale, vscale;
 last_min_scale = min;
 last_max_scale = max;
 last_can_position = pos;
 if (!s->fb || !s->crtc) {
  s->visible = false;
  return 0;
 }
 if (!s->visible)
  return 0;
 hscale = drm_rect_calc_hscale(&s->src, &s->dst, min, max);
 if (hscale < 0)
  return hscale;
 vscale = drm_rect_calc_vscale(&s->src, &s->dst, min, max);
 if (vscale < 0)
  return vscale;
 return 0;
}
'''
    prefix += '\n'.join(line for line in plane.splitlines()
                        if re.match(r'#define APPLE_\w+\s', line)) + '\n'
    prototype = dma_header[dma_header.index('struct drm_gem_dma_object *drm_fb_dma_get_gem_obj('):].split(';', 1)[0]
    prefix += prototype + ' { return (void *)fb->obj[plane]; }\n'
    prefix += block(plane_core, 'bool drm_plane_has_format(') + '\n'
    if 'struct apple_plane_layout {' in plane:
        prefix += block(plane, 'struct apple_plane_layout {') + ';\n'
        prefix += '#define HAS_MOD_CALLBACK 1\n'
        # Helpers that older revisions lack are taken when present, in
        # source order, so --ref can still build a baseline.
        for name in ('static int apple_plane_ix_bpp(',
                     'static bool apple_plane_is_ix_p030(',
                     'static bool apple_plane_ix_supported(',
                     'static bool apple_plane_mod_supported(',
                     'static bool apple_plane_format_mod_supported(',
                     'static bool apple_plane_format_mod_supported_eg(',
                     'static int apple_get_ix_layout(',
                     'static u32 apple_plane_dcp_stride(',
                     'static int apple_plane_layout(',
                     'int apple_plane_fb_extent(',
                     'static int apple_plane_get_fb_layout('):
            if name in plane:
                prefix += block(plane, name) + '\n'
        prefix += '#define HAS_EG_CALLBACK %d\n' % ('apple_plane_format_mod_supported_eg(' in plane)
        prefix += '#define HAS_FB_EXTENT %d\n' % ('int apple_plane_fb_extent(' in plane)
    else:
        prefix += '#define HAS_MOD_CALLBACK 0\n'
        # The baseline uses a struct-returning helper. Keep it unmodified so
        # --ref can reproduce the check/update mismatch rather than a model.
        start = plane.index('static struct dcp_image_layout\napple_get_ix_layout')
        prefix += block(plane, start) + '\n'
        prefix += '#define HAS_EG_CALLBACK 0\n#define HAS_FB_EXTENT 0\n'
    if has_scaling:
        prefix += '#define DCP_SCALE_HOST 1\n#define HAS_HW_SCALING 1\n'
        # The indicator's inset is its own crtc_y (dcp_ind_geometry()); the cases use 12.
        prefix += '#define IND_INSET 12\n'
        prefix += scale_header + '\n'
        prefix += r'''
static const struct drm_display_mode *dcp_crtc_phys_mode(const struct drm_crtc_state *cs) {
 return cs->adjusted_mode.hdisplay ? &cs->adjusted_mode : &cs->mode;
}
static bool dcp_scaling_supported(const struct apple_dcp *dcp) { return host_scaling_enabled; }
static struct dcp_scale_limits dcp_scale_limits_for_mode(const struct apple_dcp *dcp, const struct drm_display_mode *phys) {
 return dcp_scale_limits_init(0, phys->hdisplay, phys->vdisplay);
}
static unsigned int dcp_commit_scaling_mode(struct apple_dcp *dcp, void *crtc, struct drm_atomic_commit *commit) {
 return host_scaling_mode;
}
'''
        prefix += block(plane, 'static bool apple_plane_is_scaled(') + '\n'
        if 'apple_commit_underscan(' in plane:
            prefix += r'''
#define HAS_UNDERSCAN 1
static bool host_underscan;
static bool apple_commit_underscan(struct apple_dcp *dcp, void *crtc, struct drm_atomic_commit *commit, u32 *hborder, u32 *vborder) {
 if (hborder) *hborder = 0;
 if (vborder) *vborder = 0;
 return host_underscan;
}
'''
            prefix += block(plane, 'static int apple_plane_map_scaled(') + '\n'
        prefix += block(plane, 'static int apple_plane_check_scaled(') + '\n'
    else:
        prefix += '#define HAS_HW_SCALING 0\n'
    for name in ('static int apple_plane_atomic_check(',
                 'static struct dcp_rect drm_to_dcp_rect(',
                 'static struct dcp_rect drm_to_dcp_rect_fp(',
                 'static u32 drm_format_to_dcp(',
                 'static enum dcp_xfer_func get_xfer_func(',
                 'static enum dcp_colorspace get_colorspace('):
        prefix += block(plane, name) + '\n'
    # Planes and the kernel's indicator surface share the surface description.
    if 'int apple_surface_describe(' in plane:
        prefix += block(plane, 'int apple_surface_describe(') + '\n'
    prefix += block(plane, 'static void apple_plane_atomic_update(') + '\n'
    # A historical --ref must reproduce a layout failure on its own.
    if ref and 'dcp_is_external_h17p(target)' not in plane:
        prefix += '#define LEGACY_H17P_REF 1\n'
    return prefix + MAIN


MAIN = r'''
static struct drm_gem_dma_object gem = { .base.size = SIZE_MAX, .dma_addr = 0x100000000 };
static struct drm_gem_dma_object other = { .base.size = SIZE_MAX };
static struct drm_framebuffer fb;
static struct apple_plane_state state;
static struct apple_plane host_plane = { .base = { .base.id = 1, .state = &state.base } };
#define plane (host_plane.base)
static struct drm_atomic_commit commit;
static u64 all_modifiers[]={DRM_FORMAT_MOD_APPLE_INTERCHANGE,DRM_FORMAT_MOD_LINEAR};
static u64 linear_modifier[]={DRM_FORMAT_MOD_LINEAR};
static u32 advertised_format;
static const struct drm_plane_funcs plane_funcs={
#if HAS_MOD_CALLBACK
 .format_mod_supported=apple_plane_format_mod_supported,
#endif
};
static const struct drm_plane_funcs plane_funcs_eg={
#if HAS_EG_CALLBACK
 .format_mod_supported=apple_plane_format_mod_supported_eg,
#elif HAS_MOD_CALLBACK
 .format_mod_supported=apple_plane_format_mod_supported,
#endif
};
/* Reference Interchange model: AVD's dense P030 tiles and 128-byte regions. */
static u32 ref_align(const struct drm_format_info *f) { return f->format==DRM_FORMAT_P030?128:16; }
static u64 ref_tile(const struct drm_format_info *f,u32 i,u32 tw) {
 if(f->format==DRM_FORMAT_P030) return (u64)tw*tw*(i?20:10)/8;
 return (u64)tw*tw*f->char_per_block[i]/(drm_format_info_block_width(f,i)*drm_format_info_block_height(f,i));
}
static u64 ref_data(const struct drm_format_info *f,u32 i,u32 w,u32 h) {
 u32 tw=f->is_yuv&&!i?32:16;
 return ALIGN(DIV_ROUND_UP_ULL(w,tw)*DIV_ROUND_UP_ULL(h,tw)*ref_tile(f,i,tw),(u64)ref_align(f));
}
static u64 ref_meta(const struct drm_format_info *f,u32 i,u32 w,u32 h) {
 u32 tw=f->is_yuv&&!i?32:16;
 return ALIGN(DIV_ROUND_UP_ULL(roundup_pow_of_two(w),tw)*DIV_ROUND_UP_ULL(roundup_pow_of_two(h),tw)*(tw==32?32:8),(u64)ref_align(f));
}
static void init_eg(const struct drm_format_info *fmt,u32 w,u32 h,u64 modifier,bool eg) {
 assert(drm_format_info(fmt->format));
 memset(&fb,0,sizeof(fb));memset(&state,0,sizeof(state));warnings=0;
 host_element_geometry=eg;
 host_scaling_enabled=false;host_scaling_mode=DRM_MODE_SCALE_ASPECT;
 host_crtc.dcp=NULL;
#if HAS_PLANE_INDICATOR
 host_plane.indicator=false;
#endif
 crtc_state=(struct drm_crtc_state){.mode={.hdisplay=3840,.vdisplay=2160}};
 advertised_format=fmt->format;
 plane.format_types=&advertised_format;plane.format_count=1;
 plane.modifiers=all_modifiers;plane.modifier_count=2;plane.funcs=eg?&plane_funcs_eg:&plane_funcs;
 fb.format=fmt;fb.width=w;fb.height=h;fb.modifier=modifier;
 gem.base.size=SIZE_MAX;gem.dma_addr=0x100000000;
 state.base=(struct drm_plane_state){.crtc=&crtc_state,.fb=&fb,.visible=true,.src={0,0,64<<16,64<<16},.dst={0,0,64,64}};
 u64 next=128;
 for(u32 i=0;i<fmt->num_planes;i++) {
  u32 pw=drm_format_info_plane_width(fmt,w,i),ph=drm_format_info_plane_height(fmt,h,i);
  u32 bw=drm_format_info_block_width(fmt,i);
  fb.pitches[i]=ALIGN(DIV_ROUND_UP_ULL(pw, bw)*fmt->char_per_block[i],64);
  fb.offsets[i]=next;fb.obj[i]=&gem.base;
  if(modifier==DRM_FORMAT_MOD_LINEAR) next+=(u64)ph*fb.pitches[i]+64;
  else next=ALIGN(next+ref_data(fmt,i,pw,ph)+ref_meta(fmt,i,pw,ph)+64,128);
 }
 gem.base.size=next;
}
static void init(const struct drm_format_info *fmt,u32 w,u32 h,u64 modifier) { init_eg(fmt,w,h,modifier,false); }
static int check(void) { return apple_plane_atomic_check(&plane,&commit); }
static void update(void) { apple_plane_atomic_update(&plane,&commit);assert(!warnings); }
static void reference_layout(void) {
 const struct drm_format_info *f=fb.format;u64 end=0;
 bool p030_ix=f->format==DRM_FORMAT_P030&&fb.modifier==DRM_FORMAT_MOD_APPLE_INTERCHANGE;
 for(u32 i=0;i<f->num_planes;i++) {
  const struct dcp_plane_info *p=&state.surf.planes[i];
  u32 w=i?DIV_ROUND_UP(fb.width,f->hsub):fb.width,h=i?DIV_ROUND_UP(fb.height,f->vsub):fb.height;
  u32 bw=drm_format_info_block_width(f,i),bh=drm_format_info_block_height(f,i);
  assert(p->width==w&&p->height==h&&p->offset==fb.offsets[i]-fb.offsets[0]);
  u64 size;
  if(fb.modifier==DRM_FORMAT_MOD_LINEAR) {
   size=(u64)h*fb.pitches[i];assert(p->stride==fb.pitches[i]);
   assert(p->tile_w==bw&&p->tile_h==bh);
   assert(p->tile_size==(host_element_geometry?f->char_per_block[i]:bw*bh));
  } else {
   u32 tw=f->is_yuv&&!i?32:16,th=tw;
   u64 wt=DIV_ROUND_UP_ULL(w,tw),ht=DIV_ROUND_UP_ULL(h,th),tile=ref_tile(f,i,tw);
   u64 data=ref_data(f,i,w,h);
   size=data+ref_meta(f,i,w,h);
   assert(p->tile_w==tw&&p->tile_h==th&&p->tile_size==tile&&p->stride==wt*tile);
   const struct dcp_compression_info *c=&state.surf.compression_info[i];
   assert(c->metadata_offset==p->offset+data&&c->data_offset==p->offset);
   assert(c->row_stride==p->stride&&c->tiles_w==wt&&c->tiles_h==ht&&c->tile_bytes==tile);
   if(p030_ix) assert(IS_ALIGNED(gem.dma_addr+fb.offsets[i],128));
  }
  assert(p->size==size);assert((u64)fb.offsets[i]+size<=gem.base.size);
  end=max(end,(u64)p->offset+size);
 }
 assert(state.surf.buf_size==end&&state.iova==gem.dma_addr+fb.offsets[0]);
 assert(state.surf.stride==(p030_ix?state.surf.planes[0].stride:fb.pitches[0]));
}
/* The image AVD writes for V4L2 AX03, starting at offset 0 of its buffer. */
static void avd_p030(u32 w,u32 h,u32 cbcr,u32 end,u32 stride,u32 y_meta,u32 c_meta) {
 init_eg(&fmt_P030,w,h,DRM_FORMAT_MOD_APPLE_INTERCHANGE,true);
 fb.offsets[0]=0;fb.offsets[1]=cbcr;gem.base.size=end;
#if HAS_EG_CALLBACK
 assert(drm_plane_has_format(&plane,DRM_FORMAT_P030,DRM_FORMAT_MOD_APPLE_INTERCHANGE));
#endif
 assert(check()==0);update();reference_layout();
 assert(state.surf.buf_size==end&&state.surf.stride==stride);
 assert(state.surf.planes[1].offset==cbcr);
 assert(state.surf.compression_info[0].metadata_offset==y_meta);
 assert(state.surf.compression_info[1].metadata_offset==c_meta);
 gem.base.size=end-1;assert(check()==-EINVAL);
 printf("PASS AVD P030 %ux%u ends at %u\n",w,h,end);
}
int main(int argc,char **argv) {
 assert(argc==2);const char *test=argv[1];
 if(!strcmp(test,"matrix")) {
  const struct drm_format_info *formats[]={&fmt_XRGB8888,&fmt_XRGB2101010,&fmt_ABGR16161616F,&fmt_NV12,&fmt_NV16,&fmt_NV24,&fmt_P010,&fmt_P210,&fmt_P030,&fmt_P230};
  u32 dims[][2]={{1,1},{15,17},{16,16},{17,15},{31,33},{32,32},{33,31},{127,129},{128,128},{129,127},{1920,1080},{2560,1600},{3840,2160}};
  unsigned admitted=0,refused=0;
  for(unsigned eg=0;eg<2;eg++)
  for(unsigned f=0;f<sizeof(formats)/sizeof(*formats);f++)
   for(unsigned d=0;d<sizeof(dims)/sizeof(*dims);d++)
    for(unsigned linear=0;linear<2;linear++) {
     init_eg(formats[f],dims[d][0],dims[d][1],linear?DRM_FORMAT_MOD_LINEAR:DRM_FORMAT_MOD_APPLE_INTERCHANGE,eg);
     /* P230 Interchange is never offered; P030 only with element geometry. */
     bool ok=linear||!(f==9||(f==8&&!(eg&&HAS_EG_CALLBACK)));
#if HAS_MOD_CALLBACK
     assert(drm_plane_has_format(&plane,formats[f]->format,fb.modifier)==ok);
#endif
     if(!ok) { assert(check()==-EINVAL);refused++;continue; }
     assert(check()==0);update();reference_layout();admitted++;
    }
  printf("PASS matrix %u admitted / %u unsupported interchange refused\n",admitted,refused);return 0;
 }
 if(!strcmp(test,"reproduce")) {
  init_eg(&fmt_P230,33,33,DRM_FORMAT_MOD_APPLE_INTERCHANGE,true);fb.offsets[0]=0;fb.offsets[1]=2176;gem.base.size=4096;
  int ret=check();printf("check=%d ",ret);
  if(!ret) { update();printf("plane0-size=%u plane1-size=%u GEM=%zu\n",state.surf.planes[0].size,state.surf.planes[1].size,gem.base.size); }
  else puts("P230 interchange refused");return 0;
 }
 if(!strcmp(test,"format-advertisement")) {
  init(&fmt_P030,33,33,DRM_FORMAT_MOD_LINEAR);
  assert(!drm_plane_has_format(&plane,0,DRM_FORMAT_MOD_LINEAR));
  assert(!drm_plane_has_format(&plane,DRM_FORMAT_P030,0x42));
  assert(drm_plane_has_format(&plane,DRM_FORMAT_P030,DRM_FORMAT_MOD_LINEAR));
  assert(!drm_plane_has_format(&plane,DRM_FORMAT_P030,DRM_FORMAT_MOD_APPLE_INTERCHANGE));
#if HAS_EG_CALLBACK
  plane.funcs=&plane_funcs_eg;
  assert(drm_plane_has_format(&plane,DRM_FORMAT_P030,DRM_FORMAT_MOD_LINEAR));
  assert(drm_plane_has_format(&plane,DRM_FORMAT_P030,DRM_FORMAT_MOD_APPLE_INTERCHANGE));
  advertised_format=DRM_FORMAT_P230;
  assert(!drm_plane_has_format(&plane,DRM_FORMAT_P230,DRM_FORMAT_MOD_APPLE_INTERCHANGE));
#endif
  puts("PASS format/modifier advertisement through real DRM framework");return 0;
 }
 if(!strcmp(test,"linear-only-framework")) {
  init(&fmt_XRGB8888,64,64,DRM_FORMAT_MOD_LINEAR);
  plane.modifiers=linear_modifier;plane.modifier_count=1;
  assert(drm_plane_has_format(&plane,DRM_FORMAT_XRGB8888,DRM_FORMAT_MOD_LINEAR));
  assert(!drm_plane_has_format(&plane,DRM_FORMAT_XRGB8888,DRM_FORMAT_MOD_APPLE_INTERCHANGE));
  plane.modifier_count=0;
#if HAS_MOD_CALLBACK
  assert(!drm_plane_has_format(&plane,DRM_FORMAT_XRGB8888,DRM_FORMAT_MOD_LINEAR));
#endif
  puts("PASS linear-only plane cannot gain Interchange through callback");return 0;
 }
 if(!strcmp(test,"p030-avd-128x64")) { avd_p030(128,64,10496,15744,5120,10240,15616);return 0; }
 if(!strcmp(test,"p030-avd-4k")) { avd_p030(3840,2160,10969088,16322560,153600,10444800,16191488);return 0; }
 if(!strcmp(test,"p030-avd-8k")) { avd_p030(7680,4320,43569152,64829440,307200,41472000,64305152);return 0; }
 if(!strcmp(test,"p030-extent")) {
#if HAS_FB_EXTENT
  struct drm_mode_fb_cmd2 cmd={.width=128,.height=64,.pitches={172,172},.offsets={0,10496},
   .modifier={DRM_FORMAT_MOD_APPLE_INTERCHANGE,DRM_FORMAT_MOD_APPLE_INTERCHANGE}};
  u64 end=0;
  assert(!apple_plane_fb_extent(&fmt_P030,&cmd,&end)&&end==15744);
  cmd.offsets[1]=10560;assert(apple_plane_fb_extent(&fmt_P030,&cmd,&end)==-EINVAL);
  cmd.offsets[0]=64;cmd.offsets[1]=10624;assert(apple_plane_fb_extent(&fmt_P030,&cmd,&end)==-EINVAL);
  cmd.offsets[0]=128;cmd.offsets[1]=10624;assert(!apple_plane_fb_extent(&fmt_P030,&cmd,&end)&&end==15872);
  puts("PASS P030 framebuffer extent and plane alignment");
#else
  puts("SKIP no framebuffer extent helper");
#endif
  return 0;
 }
 if(!strcmp(test,"h17p-external")) {
#ifdef LEGACY_H17P_REF
  puts("SKIP historical reference without H17P external policy");
#else
  init(&fmt_XRGB8888,3840,2160,DRM_FORMAT_MOD_LINEAR);
  host_crtc.dcp=&host_dcp_pdev;
  plane.type=DRM_PLANE_TYPE_PRIMARY;
  state.base.src=(struct drm_rect){0,0,2477<<16,1394<<16};
  state.base.dst=(struct drm_rect){0,0,3840,2160};
  assert(check()==0 && last_can_position);
  host_dcp_inst.external_h17p=true;
  assert(check()==-ERANGE);
  assert(last_min_scale==DRM_PLANE_NO_SCALING && last_max_scale==DRM_PLANE_NO_SCALING);
  state.base.src=(struct drm_rect){0,0,3840<<16,2160<<16};
  assert(check()==0 && !last_can_position);
  plane.type=0; /* non-primary */
  assert(check()==0 && last_can_position);
  puts("PASS H17P external scale bounds and primary positioning policy");
#endif
  return 0;
 }
 if(!strcmp(test,"scale-bounds")) {
  init(&fmt_XRGB8888,512,512,DRM_FORMAT_MOD_LINEAR);
  /* Verify non-inverted DRM helper bounds (4x upscale, 2x downscale). */
  state.base.src=(struct drm_rect){0,0,64<<16,64<<16};
  state.base.dst=(struct drm_rect){0,0,256,256};
  assert(check()==0);
  assert(last_can_position);
  assert(last_min_scale==FRAC_16_16(1,4)&&last_max_scale==FRAC_16_16(2,1));
  /* >4x upscale rejected on X and Y. */
  state.base.src=(struct drm_rect){0,0,63<<16,64<<16};
  assert(check()==-ERANGE);
  state.base.src=(struct drm_rect){0,0,64<<16,63<<16};
  assert(check()==-ERANGE);
  /* Exact 2x downscale accepted; >2x downscale rejected on X and Y. */
  state.base.src=(struct drm_rect){0,0,128<<16,128<<16};
  state.base.dst=(struct drm_rect){0,0,64,64};
  assert(check()==0);
  state.base.src=(struct drm_rect){0,0,129<<16,128<<16};
  assert(check()==-ERANGE);
  state.base.src=(struct drm_rect){0,0,128<<16,129<<16};
  assert(check()==-ERANGE);
  /* Fractional-borrow width 64.75 -> 259 passes real DRM helper (16384 == 1/4),
   * while drm_rect_fp_to_int() truncates src to 64 so post-clip wire check rejects
   * 259 > 64*4 with -ERANGE and accepts 256 on both X and Y.
   */
  state.base.src=(struct drm_rect){0x8000,0,(65<<16)+0x4000,64<<16};
  state.base.dst=(struct drm_rect){0,0,259,64};
  assert(check()==-ERANGE);
  state.base.dst=(struct drm_rect){0,0,256,64};
  assert(check()==0);
  state.base.src=(struct drm_rect){0,0x8000,64<<16,(65<<16)+0x4000};
  state.base.dst=(struct drm_rect){0,0,64,259};
  assert(check()==-ERANGE);
  state.base.dst=(struct drm_rect){0,0,64,256};
  assert(check()==0);
  puts("PASS plane hardware scaling bounds (4x upscale, 2x downscale, post-clip)");
  return 0;
 }
 if(!strcmp(test,"scaled-plane")) {
#if HAS_HW_SCALING
  /* Scaled primary plane maps 2944x1912 onto 2560x1664 full aspect and updates dst_rect. */
  init(&fmt_XRGB8888,5120,3328,DRM_FORMAT_MOD_LINEAR);
  host_scaling_enabled=true;host_crtc.dcp=&host_dcp_pdev;host_scaling_mode=DRM_MODE_SCALE_ASPECT;
  crtc_state.mode=(struct drm_display_mode){.hdisplay=2944,.vdisplay=1912};
  crtc_state.adjusted_mode=(struct drm_display_mode){.hdisplay=2560,.vdisplay=1664};
  state.base.src=(struct drm_rect){0,0,2944<<16,1912<<16};
  state.base.dst=(struct drm_rect){0,0,2944,1912};
  assert(check()==0);assert(state.has_scaled_dst);
  update();
  assert(state.dst_rect.x==0&&state.dst_rect.y==0&&state.dst_rect.w==2560&&state.dst_rect.h==1664);

  /* Center scaling on 2048x1332 places viewport centered inside 2560x1664. */
  host_scaling_mode=DRM_MODE_SCALE_CENTER;
  crtc_state.mode=(struct drm_display_mode){.hdisplay=2048,.vdisplay=1332};
  state.base.src=(struct drm_rect){0,0,2048<<16,1332<<16};
  state.base.dst=(struct drm_rect){0,0,2048,1332};
  assert(check()==0);assert(state.has_scaled_dst);
  update();
  assert(state.dst_rect.x==256&&state.dst_rect.y==166&&state.dst_rect.w==2048&&state.dst_rect.h==1332);

  /* DRM_MODE_SCALE_NONE must reject scaled logical modes rather than upscaling them. */
  host_scaling_mode=DRM_MODE_SCALE_NONE;
  crtc_state.mode=(struct drm_display_mode){.hdisplay=1536,.vdisplay=864};
  crtc_state.adjusted_mode=(struct drm_display_mode){.hdisplay=1920,.vdisplay=1080};
  state.base.src=(struct drm_rect){0,0,1536<<16,864<<16};
  state.base.dst=(struct drm_rect){0,0,1536,864};
  assert(check()==-EINVAL);
  crtc_state.adjusted_mode=(struct drm_display_mode){.hdisplay=2560,.vdisplay=1664};

  /* Scaled >2x downscale (5124x3328 -> 2560x1664) rejected with -ERANGE. */
  host_scaling_mode=DRM_MODE_SCALE_ASPECT;
  crtc_state.mode=(struct drm_display_mode){.hdisplay=5124,.vdisplay=3328};
  state.base.src=(struct drm_rect){0,0,5124<<16,3328<<16};
  state.base.dst=(struct drm_rect){0,0,5124,3328};
  assert(check()==-ERANGE);

#ifdef HAS_UNDERSCAN
  /* Underscan on 1080p: a full-screen plane gets borders; one at 32 px or 2x keeps its size. */
  crtc_state.mode=(struct drm_display_mode){.hdisplay=1920,.vdisplay=1080};
  crtc_state.adjusted_mode=crtc_state.mode;
  static const unsigned int rects[][4]={{640,360,320,180},{32,32,32,32},{1920,1080,1920,1080}};
  for(unsigned int i=0;i<3;i++){
   state.base.src=(struct drm_rect){0,0,rects[i][0]<<16,rects[i][1]<<16};
   state.base.dst=(struct drm_rect){0,0,rects[i][2],rects[i][3]};
   assert(check()==0);
   host_underscan=true;assert(check()==0);assert(state.has_scaled_dst);
   if(i<2) assert(state.scaled_dst.w==rects[i][2]&&state.scaled_dst.h==rects[i][3]);
   else assert(state.scaled_dst.w==1768&&state.scaled_dst.h==982);
   host_underscan=false;
  }
  crtc_state.adjusted_mode=(struct drm_display_mode){.hdisplay=2560,.vdisplay=1664};
#endif

  /* Scaled destination mapping below 32 px rejected with -EINVAL. */
  crtc_state.mode=(struct drm_display_mode){.hdisplay=5120,.vdisplay=3328};
  state.base.src=(struct drm_rect){0,0,60<<16,60<<16};
  state.base.dst=(struct drm_rect){0,0,60,60};
  assert(check()==-EINVAL);

#if HAS_NATIVE_INDICATOR
  /* The reserved plane delegates to the native renderer in scaled and native modes. */
  init(&fmt_XRGB8888,48,48,DRM_FORMAT_MOD_LINEAR);
  host_scaling_enabled=true;host_crtc.dcp=&host_dcp_pdev;host_plane.indicator=true;
  crtc_state.mode=(struct drm_display_mode){.hdisplay=2048,.vdisplay=1332};
  crtc_state.adjusted_mode=(struct drm_display_mode){.hdisplay=2560,.vdisplay=1664};
  state.base.crtc_x=0;state.base.crtc_y=0;state.base.crtc_w=48;state.base.crtc_h=48;
  state.base.src=(struct drm_rect){0,0,48<<16,48<<16};
  state.base.dst=(struct drm_rect){0,0,48,48};
  assert(check()==0);
  assert(host_indicator_checks==1);
  assert(state.base.crtc_x==(2560-48)/2);
  update();
  assert(state.dst_rect.x==(2560-48)/2&&state.dst_rect.y==0);
  assert(state.dst_rect.w==48&&state.dst_rect.h==48);

  crtc_state.mode=crtc_state.adjusted_mode;
  assert(check()==0);
  assert(host_indicator_checks==2);
  assert(state.base.crtc_x==(2560-48)/2);
  puts("PASS scaled plane geometry, viewport mapping, and native indicator placement");
#else
  /* The capture indicator is no plane: it has its own swap slot (dcp-indicator.c). */
  puts("PASS scaled plane geometry and viewport mapping");
#endif
#else
  puts("SKIP no hardware scaling helpers");
#endif
  return 0;
 }
 init(&fmt_XRGB8888,33,33,DRM_FORMAT_MOD_APPLE_INTERCHANGE);
 if(!strcmp(test,"gem-short")) {
  assert(check()==0);update();gem.base.size=fb.offsets[0]+state.surf.planes[0].size-1;
 } else if(!strcmp(test,"gem-exact")) {
  assert(check()==0);update();gem.base.size=fb.offsets[0]+state.surf.planes[0].size;
  assert(check()==0);update();reference_layout();puts("PASS exact GEM boundary");return 0;
 } else if(!strcmp(test,"offset-wrap")) { fb.offsets[0]=U32_MAX-15;gem.base.size=U32_MAX;
 } else if(!strcmp(test,"relative-wrap")) {
  init(&fmt_NV12,64,64,DRM_FORMAT_MOD_LINEAR);fb.offsets[0]=0;fb.offsets[1]=U32_MAX-15;gem.base.size=(u64)U32_MAX*2;
 } else if(!strcmp(test,"backwards-offset")) {
  init(&fmt_NV12,64,64,DRM_FORMAT_MOD_LINEAR);fb.offsets[1]=fb.offsets[0]-1;
 } else if(!strcmp(test,"ix-overlap")) {
  init(&fmt_NV12,64,64,DRM_FORMAT_MOD_APPLE_INTERCHANGE);fb.offsets[1]=fb.offsets[0]+16;
 } else if(!strcmp(test,"different-object")) { init(&fmt_NV12,64,64,DRM_FORMAT_MOD_LINEAR);fb.obj[1]=&other.base;
 } else if(!strcmp(test,"missing-object")) { init(&fmt_NV12,64,64,DRM_FORMAT_MOD_LINEAR);fb.obj[1]=NULL;
 } else if(!strcmp(test,"later-plane-short")) {
  init(&fmt_NV12,64,64,DRM_FORMAT_MOD_LINEAR);fb.offsets[1]=16384;gem.base.size=16384+32*64-1;
 } else if(!strcmp(test,"data-overflow")) { fb.width=65536;fb.height=65536;gem.base.size=SIZE_MAX;
 } else if(!strcmp(test,"stride-overflow")) { fb.width=0x40000000;fb.height=1;gem.base.size=SIZE_MAX;
 } else if(!strcmp(test,"meta-sum-overflow")) { fb.width=32752;fb.height=32768;gem.base.size=SIZE_MAX;
 } else if(!strcmp(test,"linear-overflow")) { init(&fmt_XRGB8888,64,64,DRM_FORMAT_MOD_LINEAR);fb.pitches[0]=0x10000000;gem.base.size=SIZE_MAX;
 } else if(!strcmp(test,"linear-short")) {
  init(&fmt_XRGB8888,33,33,DRM_FORMAT_MOD_LINEAR);gem.base.size=fb.offsets[0]+fb.height*fb.pitches[0]-1;
 } else if(!strcmp(test,"p030-no-element-geometry")) {
  init_eg(&fmt_P030,128,64,DRM_FORMAT_MOD_APPLE_INTERCHANGE,false);fb.offsets[0]=0;fb.offsets[1]=10496;
 } else if(!strcmp(test,"p030-misaligned-plane")) {
  init_eg(&fmt_P030,128,64,DRM_FORMAT_MOD_APPLE_INTERCHANGE,true);fb.offsets[0]=0;fb.offsets[1]=10560;
 } else if(!strcmp(test,"p030-misaligned-offset")) {
  init_eg(&fmt_P030,128,64,DRM_FORMAT_MOD_APPLE_INTERCHANGE,true);fb.offsets[0]=1;fb.offsets[1]=10497;
 } else if(!strcmp(test,"p030-misaligned-dma")) {
  init_eg(&fmt_P030,128,64,DRM_FORMAT_MOD_APPLE_INTERCHANGE,true);fb.offsets[0]=0;fb.offsets[1]=10496;gem.dma_addr+=64;
 } else if(!strcmp(test,"p230-interchange")) { init_eg(&fmt_P230,128,64,DRM_FORMAT_MOD_APPLE_INTERCHANGE,true);
 } else if(!strcmp(test,"nonvisible-fractional")) { init(&fmt_P230,33,33,DRM_FORMAT_MOD_APPLE_INTERCHANGE);state.base.visible=false;
 } else if(!strcmp(test,"nonvisible-valid")) {
  state.base.visible=false;assert(check()==0);update();reference_layout();puts("PASS nonvisible valid geometry");return 0;
 } else if(!strcmp(test,"invisible-disable")) {
  state.base.crtc=NULL;state.base.fb=NULL;assert(check()==0);update();assert(!state.surf.buf_size);puts("PASS disabled plane");return 0;
 } else { fprintf(stderr,"unknown case %s\n",test);return 2; }
 assert(check()==-EINVAL);printf("PASS refusal %s\n",test);return 0;
}
'''

CASES = ('matrix', 'format-advertisement', 'linear-only-framework', 'gem-short', 'gem-exact', 'offset-wrap', 'relative-wrap',
         'backwards-offset', 'ix-overlap', 'different-object', 'missing-object', 'later-plane-short',
         'data-overflow', 'stride-overflow', 'meta-sum-overflow', 'linear-overflow',
         'linear-short', 'p030-avd-128x64', 'p030-avd-4k', 'p030-avd-8k', 'p030-extent',
         'p030-no-element-geometry', 'p030-misaligned-plane', 'p030-misaligned-offset',
         'p030-misaligned-dma', 'p230-interchange', 'nonvisible-fractional',
         'nonvisible-valid', 'invisible-disable', 'h17p-external', 'scale-bounds', 'scaled-plane')
MUTATIONS = {
    'callback-ignores-plane-modifiers': ('if (i == plane->modifier_count)', 'if (i == plane->modifier_count && false)'),
    'fractional-allowed': ('bits % block_pixels)', 'false)'),
    'callback-advertises-fractional': ('if (apple_plane_ix_bpp(fmt, i, &bpp))', 'if (apple_plane_ix_bpp(fmt, i, &bpp) && false)'),
    'gem-bound-removed': ('(u64)fb->offsets[0] + *buf_size > first->base.size', 'false'),
    'stride-overflow-ignored': ('check_mul_overflow(layout->width_tiles, layout->tile_bytes,\n\t\t\t       &out->stride)', '(out->stride = layout->width_tiles * layout->tile_bytes, false)'),
    'relative-overflow-ignored': ('check_add_overflow(p->offset, p->size, &end)', '(end = p->offset + p->size, (void)end, false)'),
    'ix-overlap-allowed': ('if (p->offset < prev_end ||', 'if ((p->offset < prev_end && false) ||'),
    'data-overflow-ignored': ('check_mul_overflow(out->stride, layout->height_tiles, &bytes)', '(bytes = out->stride * layout->height_tiles, false)'),
    'meta-sum-overflow-ignored': ('check_add_overflow(layout->meta_offset, layout->meta_size,\n\t\t\t       &out->size)', '(out->size = layout->meta_offset + layout->meta_size, false)'),
    'linear-overflow-ignored': ('check_mul_overflow(p->height, pitches[i], &p->size)', '(p->size = p->height * pitches[i], false)'),
    'p030-dense-bpp-removed': ('*bpp = plane ? 20 : 10;', '*bpp = plane ? 32 : 16;'),
    'p030-element-geometry-gate-removed': ('if (fmt->format == DRM_FORMAT_P030 && !element_geometry)', 'if (false)'),
    'p030-region-align-removed': ('fmt->format == DRM_FORMAT_P030 ? APPLE_IX_P030_ALIGN :', 'false ? APPLE_IX_P030_ALIGN :'),
    'p030-offset-align-removed': ('!IS_ALIGNED(offsets[i], APPLE_IX_P030_ALIGN)', 'false'),
    'p030-dma-align-removed': ('!IS_ALIGNED(first->dma_addr + fb->offsets[i], APPLE_IX_P030_ALIGN)', 'false'),
    'p030-pitch-as-stride': ('return planes[0].stride;', 'return fb->pitches[0];'),
    'h17p-external-scale-allowed': ('if (target && dcp_is_external_h17p(target))', 'if (false)'),
    'h17p-primary-position-allowed': ('plane->type != DRM_PLANE_TYPE_PRIMARY,', 'true,'),
    'inverted-scale-bounds': ('scaled ? 1 : FRAC_16_16(1, 4),\n\t\t\t\t\t\t  scaled ? INT_MAX : FRAC_16_16(2, 1),',
                              'scaled ? 1 : FRAC_16_16(1, 2),\n\t\t\t\t\t\t  scaled ? INT_MAX : FRAC_16_16(4, 1),'),
    'post-clip-scale-removed': ('if ((u64)dst_w > (u64)src_w * 4 || (u64)dst_h > (u64)src_h * 4 ||\n\t    (u64)src_w > (u64)dst_w * 2 || (u64)src_h > (u64)dst_h * 2)',
                                'if (((u64)dst_w > (u64)src_w * 4 || (u64)dst_h > (u64)src_h * 4 ||\n\t    (u64)src_w > (u64)dst_w * 2 || (u64)src_h > (u64)dst_h * 2) && false)'),
    'scaled-plane-check-skipped': ('if (scaled)\n\t\treturn apple_plane_check_scaled(',
                                   'if (scaled && false)\n\t\treturn apple_plane_check_scaled('),
    'scaled-dst-update-ignored': ('new_state->dst_rect = new_state->has_scaled_dst ?',
                                  'new_state->dst_rect = (new_state->has_scaled_dst && false) ?'),
    'scale-header-none-as-aspect': ('case DRM_MODE_SCALE_NONE:\n\t\tif (virt_w != phys_w || virt_h != phys_h)\n\t\t\treturn -EINVAL;',
                                    'case DRM_MODE_SCALE_NONE:\n\t\tif (false)\n\t\t\treturn -EINVAL;'),
}


def run(label, text, output):
    path = output / label
    path.mkdir(parents=True, exist_ok=True)
    source = path / 'host.c'
    source.write_text(text)
    command = shlex.split(os.environ.get('HOSTCC', 'clang')) + [
        '-std=gnu23', '-Wall', '-Werror', '-Wno-unused-function', '-O1', '-g', '-fsanitize=address,undefined',
        '-fno-omit-frame-pointer', str(source), '-o', str(path / 'host')]
    (path / 'command.json').write_text(json.dumps(command) + '\n')
    built = subprocess.run(command, text=True, capture_output=True, timeout=120)
    (path / 'build.log').write_text(built.stdout + built.stderr)
    result = {'class': 'NOBUILD' if built.returncode else 'RAN', 'source_sha256': hashlib.sha256(text.encode()).hexdigest(), 'cases': {}}
    if built.returncode:
        return result
    for case in (*CASES, 'reproduce'):
        ran = subprocess.run([str(path / 'host'), case], text=True, capture_output=True, timeout=30)
        (path / (case + '.log')).write_text(ran.stdout + ran.stderr)
        result['cases'][case] = ran.returncode
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path(__file__).resolve().parents[6])
    parser.add_argument('--output', type=Path, default=None)
    parser.add_argument('--ref', help='also reproduce admission on this old public source revision')
    parser.add_argument('--mutations', action='store_true')
    parser.add_argument('--callback-ref', help='also test this old callback on the fixed helper and real DRM framework')
    args = parser.parse_args()
    root = args.source.resolve()
    output = args.output or Path(tempfile.mkdtemp(prefix='apple-plane-layout-'))
    output.mkdir(parents=True, exist_ok=True)
    report = {'control': run('control', unit(root), output)}
    valid = report['control']['class'] == 'RAN' and not any(report['control']['cases'].values())
    if args.ref:
        report['baseline'] = run('baseline', unit(root, args.ref), output)
        valid &= report['baseline']['class'] == 'RAN' and any(report['baseline']['cases'].values())
    if args.callback_ref:
        report['old_callback'] = run('old-callback', unit(root, callback_ref=args.callback_ref), output)
        valid &= report['old_callback']['class'] == 'RAN' and report['old_callback']['cases'].get('linear-only-framework', 0) != 0
    if args.mutations:
        report['mutants'] = {}
        for name in MUTATIONS:
            result = run(name, unit(root, mutation=name), output)
            result['class'] = 'KILLED' if result['class'] == 'RAN' and any(result['cases'].values()) else result['class']
            report['mutants'][name] = result
            valid &= result['class'] == 'KILLED'
        report['after_control'] = run('after-control', unit(root), output)
        valid &= report['after_control']['class'] == 'RAN' and not any(report['after_control']['cases'].values())
    report['valid'] = bool(valid)
    (output / 'receipt.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'valid': bool(valid), 'output': str(output), 'control': report['control']['class'],
                      'baseline': report.get('baseline', {}).get('class'),
                      'mutants': {k: v['class'] for k, v in report.get('mutants', {}).items()}}))
    return 0 if valid else 1


if __name__ == '__main__':
    raise SystemExit(main())
