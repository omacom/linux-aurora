# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Synthetic firmware colour data through the production parser and EDID builder."""
import copy
from common import apple_function, block
import struct
import desktop
import rate


def panel(root, output):
    def adt_node(props, children=()):
        data = bytearray(struct.pack('<II', len(props), len(children)))
        for name, value in props:
            data += name.encode().ljust(32, b'\0') + struct.pack('<I', len(value)) + value
            data += b'\0' * (-len(data) % 4)
        return bytes(data) + b''.join(children)

    def target_adt(name, coefficients):
        matrix = struct.pack('<I9i', 1, *coefficients)
        product = adt_node((('name', b'product\0'),
                            ('artwork-display-gamut', name.encode() + b'\0'),
                            ('primary-calibration-matrix', matrix)))
        return adt_node((('name', b'device-tree\0'),), (product,))

    q24 = 1 << 24
    # Deliberately simple row-neutral matrices, unrelated to any panel data.
    p3_adt = target_adt('P3', (q24 + q24 // 16, -q24 // 16, 0,
                               0, q24, 0, 0, 0, q24))
    srgb_adt = target_adt('sRGB', (q24, 0, 0,
                                   -q24 // 32, q24 + q24 // 32, 0, 0, 0, q24))
    fixture = rate.parser_fixture(root)
    unit = desktop.panel_identity(root).split('int main(int argc, char **argv)')[0]
    base = root / 'drivers/gpu/drm/apple'
    unit += r'''
typedef int32_t s32;
#define ALIGN(x,n) (((x)+(n)-1)&~((n)-1))
#define SZ_16M (16U<<20)
static u32 get_unaligned_le32(const void *p) {u32 n;memcpy(&n,p,4);return n;}
'''
    unit += block((base / 'dcp-panel-adt.h').read_text(), 'struct dcp_panel_adt {') + ';\n'
    unit += '\n'.join(line for line in (base / 'dcp-panel-adt.c').read_text().splitlines()
                       if not line.startswith('#include'))
    unit += 'static const u8 p3_adt[]={%s};\n' % ','.join(map(str, p3_adt))
    unit += 'static const u8 srgb_adt[]={%s};\n' % ','.join(map(str, srgb_adt))
    # Standard colour-space coordinates, never a captured panel calibration.
    p3 = {'Chromaticity': {'Red': {'X': 44564, 'Y': 20972},
                          'Green': {'X': 17367, 'Y': 45220},
                          'Blue': {'X': 9830, 'Y': 3932}},
          'DefaultWhitePoint': {'X': 20493, 'Y': 21561, 'Gamma': 144179},
          'ProductAttributes': {'ManufacturerID': 'TST', 'ProductID': 42,
                                'ProductName': 'Synthetic', 'SerialNumber': 123}}
    srgb = copy.deepcopy(p3)
    srgb['Chromaticity']['Red'] = {'X': 41943, 'Y': 21627}
    srgb['Chromaticity']['Green'] = {'X': 19661, 'Y': 39322}
    absent = {'ProductAttributes': p3['ProductAttributes']}
    white_only = copy.deepcopy(p3); del white_only['Chromaticity']
    chroma_only = copy.deepcopy(p3); del chroma_only['DefaultWhitePoint']
    zero = copy.deepcopy(p3); zero['Chromaticity']['Red']['X'] = 0
    gamma = copy.deepcopy(p3); del gamma['DefaultWhitePoint']['Gamma']
    bad_gamma = copy.deepcopy(p3); bad_gamma['DefaultWhitePoint']['Gamma'] = 65535
    wrong_type = copy.deepcopy(p3); wrong_type['Chromaticity'] = 'P3'
    # The wire encoder supports an ordered multimap to exercise duplicate keys.
    pairs = fixture['ObjectPairs']
    duplicate = pairs(list(p3.items()) + [('Chromaticity', p3['Chromaticity'])])
    duplicate_white = pairs(list(p3.items()) + [('DefaultWhitePoint', p3['DefaultWhitePoint'])])
    duplicate_bad = pairs(list(zero.items()) + [('Chromaticity', p3['Chromaticity'])])
    inputs = [p3, srgb, absent, white_only, chroma_only, zero, gamma, bad_gamma,
              wrong_type, duplicate, duplicate_white, duplicate_bad]
    for i, value in enumerate(inputs):
        raw = bytearray(struct.pack('<I', 0xd3)); fixture['wire'](value, raw)
        unit += 'static const u8 color_%u[]={%s};\n' % (i, ','.join(map(str, raw)))
    unit += 'static const u8 *const colors[]={%s};\n' % ','.join('color_%u' % i for i in range(len(inputs)))
    unit += 'static const size_t sizes[]={%s};\n' % ','.join('sizeof(color_%u)' % i for i in range(len(inputs)))
    unit += 'static const unsigned inputs=%u;\n' % len(inputs)
    unit += r'''
static struct dcp_display_metadata decode(const u8 *raw, size_t size)
{
    struct dcp_parse_ctx ctx;
    struct dcp_display_metadata metadata;
    assert(!parse(raw,size,&ctx) && !parse_panel_metadata(&ctx,&metadata));
    assert(!strcmp(metadata.manufacturer,"TST") && metadata.product==42);
    return metadata;
}
static const struct dcp_display_mode timing={.mode={
    .clock=148500,.hdisplay=1920,.hsync_start=2008,.hsync_end=2052,.htotal=2200,
    .vdisplay=1080,.vsync_start=1084,.vsync_end=1089,.vtotal=1125,
    .flags=DRM_MODE_FLAG_PHSYNC|DRM_MODE_FLAG_PVSYNC,.type=DRM_MODE_TYPE_PREFERRED}};
static void check(const struct dcp_display_metadata *metadata, bool color, const char *path)
{
    const struct drm_edid *edid=dcp_panel_edid(metadata,NULL,&timing,1,300,170);
    assert(!IS_ERR(edid) && drm_edid_valid(edid));
    const u8 *raw=(const void *)&edid->raw;
    if(color) {
        u32 expected[8]={metadata->chromaticity[0][0],metadata->chromaticity[0][1],
            metadata->chromaticity[1][0],metadata->chromaticity[1][1],
            metadata->chromaticity[2][0],metadata->chromaticity[2][1],
            metadata->white[0],metadata->white[1]};
        for(unsigned i=0;i<8;i++) {
            u8 low=raw[i<4?25:26];
            u32 coordinate=(u32)raw[27+i]<<2 | ((low>>(6-2*(i%4)))&3);
            assert(coordinate==(expected[i]+32)/64);
        }
        assert(raw[23]==(metadata->gamma?120:255));
    } else {
        assert(raw[23]==255);
        for(unsigned i=27;i<33;i++)assert(!raw[i]);
        assert(!raw[25] && !(raw[26]&0xf0));
    }
    if(path) {FILE *file=fopen(path,"wb");assert(file);assert(fwrite(raw,128,1,file)==1);fclose(file);}
    drm_edid_free(edid);
}
/* EDID bytes 23..34: gamma, features and the ten-bit chromaticities. */
static void colour(const struct dcp_display_metadata *metadata,
                   const struct dcp_color_space *target, u8 *out)
{
    const struct drm_edid *edid=dcp_panel_edid(metadata,target,&timing,1,300,170);
    assert(!IS_ERR(edid) && drm_edid_valid(edid));
    memcpy(out,(const u8 *)&edid->raw+23,12);
    drm_edid_free(edid);
}
int main(int argc, char **argv)
{
    assert(argc==3);
    struct dcp_display_metadata p3=decode(color_0,sizeof(color_0));
    struct dcp_display_metadata srgb=decode(color_1,sizeof(color_1));
    assert(p3.gamma==144179 && p3.chromaticity[0][0]==44564 && p3.white[0]==20493);
    assert(srgb.chromaticity[0][0]==41943);
    check(&p3,true,argv[1]);check(&srgb,true,argv[2]);
'''
    for i in range(2, len(inputs)):
        if i == 6:
            unit += f'{{struct dcp_display_metadata m=decode(color_{i},sizeof(color_{i}));assert(!m.gamma && m.white[0] && m.chromaticity[0][0]);check(&m,true,NULL);}}\n'
            continue
        unit += f'{{struct dcp_display_metadata m=decode(color_{i},sizeof(color_{i}));assert(!m.gamma && !m.white[0] && !m.chromaticity[0][0]);check(&m,false,NULL);}}\n'
    unit += r'''
    struct dcp_display_metadata invalid=p3;
    memcpy(invalid.chromaticity[1],invalid.chromaticity[0],sizeof(invalid.chromaticity[0]));
    check(&invalid,false,NULL);
    invalid=p3;invalid.white[0]=1;invalid.white[1]=1;check(&invalid,false,NULL);
    invalid=p3;invalid.chromaticity[0][0]=65535;check(&invalid,false,NULL);
    /* Raw ADT targets name the same standard coordinates as the fixtures. */
    struct dcp_panel_adt p3_panel={0},srgb_panel={0};
    assert(!dcp_panel_adt_parse(p3_adt,sizeof(p3_adt),&p3_panel));
    assert(!dcp_panel_adt_parse(srgb_adt,sizeof(srgb_adt),&srgb_panel));
    assert(p3_panel.gamut==DCP_PANEL_GAMUT_DISPLAY_P3);
    assert(srgb_panel.gamut==DCP_PANEL_GAMUT_SRGB);
    const struct dcp_color_space *p3_target=dcp_panel_gamut_color_space(p3_panel.gamut);
    const struct dcp_color_space *srgb_target=dcp_panel_gamut_color_space(srgb_panel.gamut);
    assert(!IS_ERR(p3_target) && !IS_ERR(srgb_target));
    assert(IS_ERR(dcp_color_space_lookup("p3")) && IS_ERR(dcp_color_space_lookup("")) &&
           IS_ERR(dcp_color_space_lookup(NULL)) && IS_ERR(dcp_color_space_lookup("Display-P3")));
    assert(!memcmp(p3_target->chromaticity,p3.chromaticity,sizeof(p3.chromaticity)));
    assert(!memcmp(p3_target->white,p3.white,sizeof(p3.white)) && p3_target->gamma==p3.gamma);
    assert(!memcmp(srgb_target->chromaticity,srgb.chromaticity,sizeof(srgb.chromaticity)));
    assert(!memcmp(srgb_target->white,srgb.white,sizeof(srgb.white)) && srgb_target->gamma==srgb.gamma);
    for (unsigned n=0;n<sizeof(p3_adt);n++) {
        struct dcp_panel_adt panel={.identity={.manufacturer="TST"}},before=panel;
        assert(dcp_panel_adt_parse(p3_adt,n,&panel)<0);
        assert(!memcmp(&panel,&before,sizeof(panel)));
    }
    {
        u8 firmware[12],named[12],plain[12];
        struct dcp_display_metadata none=decode(color_2,sizeof(color_2));
        /* No firmware primaries: the target gives the firmware-equivalent EDID. */
        colour(&p3,NULL,firmware);colour(&none,p3_target,named);
        assert(!memcmp(firmware,named,sizeof(named)) && named[0]==120);
        colour(&srgb,NULL,firmware);colour(&none,srgb_target,named);
        assert(!memcmp(firmware,named,sizeof(named)));
        /* Firmware primaries win over a different target. */
        colour(&srgb,p3_target,named);assert(!memcmp(firmware,named,sizeof(named)));
        /* Absent, partial or rejected firmware colour falls back to the target. */
        colour(&p3,NULL,firmware);
        for (unsigned i=2;i<inputs;i++) {
            struct dcp_display_metadata m=decode(colors[i],sizes[i]);
            if (i==6) continue; /* primaries without gamma are firmware colour */
            colour(&m,p3_target,named);assert(!memcmp(firmware,named,sizeof(named)));
        }
        struct dcp_display_metadata rejected=p3;rejected.chromaticity[0][0]=65535;
        colour(&rejected,p3_target,named);assert(!memcmp(firmware,named,sizeof(named)));
        /* Without a target the white-only block is unchanged. */
        colour(&none,NULL,plain);
        assert(plain[0]==255 && !plain[2] && !(plain[3]&0xf0));
    }
    /* A ProductAttributes-only setter must preserve the established colour. */
    struct apple_dcp d={.fw_compat=5,.has_panel=true,.connector=&d};
    __typeof__(*d.panel_identity) state={0};d.panel_identity=&state;notifications=0;
    dcp_panel_metadata_replace(&d,&p3);assert(notifications==1);
    struct dcp_display_metadata partial=decode(color_2,sizeof(color_2));
    dcp_panel_metadata_replace(&d,&partial);
    assert(notifications==1 && !memcmp(&state.metadata,&p3,sizeof(p3)));
    /* Newly reported primaries with unknown gamma must not inherit an old gamma. */
    struct dcp_display_metadata unknown_gamma=decode(color_6,sizeof(color_6));
    dcp_panel_metadata_replace(&d,&unknown_gamma);
    assert(notifications==2 && !state.metadata.gamma && state.metadata.white[0]);
    dcp_panel_metadata_replace(&d,&partial);
    assert(notifications==2 && !state.metadata.gamma && state.metadata.white[0]);
    /* A replacement panel must not inherit another serial's colour data. */
    partial.serial++;
    dcp_panel_metadata_replace(&d,&partial);
    assert(notifications==3 && !state.metadata.gamma);
    return 0;
}
'''
    return unit, ((str(output/'panel-display-p3.edid'), str(output/'panel-srgb.edid')),)


def ctm(root):
    """The DRM CTM as the firmware's set_matrix coefficients (shared helper)."""
    core = (root / 'drivers/gpu/drm/drm_color_mgmt.c').read_text()
    unit = r'''
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef uint64_t u64;
typedef int64_t s64;
typedef uint32_t u32;
#define BIT_ULL(n) (1ULL << (n))
#define WARN_ON(x) ((void)(x))
#define clamp_val(v, lo, hi) ((v) < (lo) ? (lo) : (v) > (hi) ? (hi) : (v))
struct drm_color_ctm { u64 matrix[9]; };
'''
    unit += block(core, 'u64 drm_color_ctm_s31_32_to_qm_n(') + '\n'
    unit += apple_function(root, 'dcp_ctm_to_fw')
    unit += r'''
#define NEG (1ULL << 63)
int main(void)
{
    u64 fw[9];
    /* NULL: identity, 1.0 is 1 << 32 on the diagonal. */
    dcp_ctm_to_fw(fw, NULL);
    for (int i = 0; i < 9; i++)
        assert(fw[i] == (i % 4 == 0 ? 1ULL << 32 : 0));
    /* Positive coefficients are the same in both encodings. */
    struct drm_color_ctm pos = {{ 1ULL << 32, 0x40000000, 0, 3ULL << 31, 1, 0x7fffffffffffffffULL,
                                  0, 0x123456789ULL, 2ULL << 32 }};
    dcp_ctm_to_fw(fw, &pos);
    for (int i = 0; i < 9; i++)
        assert(fw[i] == pos.matrix[i]);
    /* Negative coefficients become two's complement Q32.32. */
    struct drm_color_ctm neg = {{ NEG | 0x40000000, NEG | 1ULL << 32, NEG, NEG | 1,
                                  NEG | 0x7fffffffffffffffULL, NEG | 3ULL << 31, 0, 0, 0 }};
    dcp_ctm_to_fw(fw, &neg);
    assert(fw[0] == 0xffffffffc0000000ULL);   /* -0.25 */
    assert((s64)fw[1] == -(s64)(1LL << 32));  /* -1.0 */
    assert(fw[2] == 0);                       /* negative zero */
    assert((s64)fw[3] == -1);                 /* smallest step */
    assert((s64)fw[4] == -0x7fffffffffffffffLL);
    assert((s64)fw[5] == -(s64)(3LL << 31));  /* -1.5 */
    for (int i = 0; i < 6; i++)
        assert(i == 2 || (s64)fw[i] < 0);
    return 0;
}
'''
    return unit


def v27_ideal_screen_space(root):
    """Firmware 27 ideal screen space: DT override precedence and ADT gamut fallback."""
    def adt_node(props, children=()):
        data = bytearray(struct.pack('<II', len(props), len(children)))
        for name, value in props:
            data += name.encode().ljust(32, b'\0') + struct.pack('<I', len(value)) + value
            data += b'\0' * (-len(data) % 4)
        return bytes(data) + b''.join(children)

    def target_adt(name, coefficients):
        matrix = struct.pack('<I9i', 1, *coefficients)
        product = adt_node((('name', b'product\0'),
                            ('artwork-display-gamut', name.encode() + b'\0'),
                            ('primary-calibration-matrix', matrix)))
        return adt_node((('name', b'device-tree\0'),), (product,))

    base = root / 'drivers/gpu/drm/apple'
    dcp_read_adt = block((base / 'dcp.c').read_text(), 'static void dcp_panel_read_adt(')
    assert 'dcp->panel.gamut = ret ? DCP_PANEL_GAMUT_UNSPECIFIED : panel.gamut;' in dcp_read_adt

    q24 = 1 << 24
    p3_adt = target_adt('P3', (q24 + q24 // 16, -q24 // 16, 0,
                               0, q24, 0, 0, 0, q24))
    srgb_adt = target_adt('sRGB', (q24, 0, 0,
                                   -q24 // 32, q24 + q24 // 32, 0, 0, 0, q24))
    empty_adt = adt_node((('name', b'device-tree\0'),))

    meta_h = (base / 'dcp-display-metadata.h').read_text()
    iomfb_v27 = (base / 'iomfb_v27.c').read_text()
    unit = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t s32;
typedef int64_t s64;
typedef uint32_t __le32;

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ALIGN(x, n) (((x) + (n) - 1) & ~((n) - 1))
#define SZ_16M (16U << 20)
#define U16_MAX 0xffffU
#define ERR_PTR(err) ((void *)(intptr_t)(err))
#define IS_ERR(ptr) ((uintptr_t)(ptr) >= (uintptr_t)-4095)
#define PTR_ERR(ptr) ((int)(intptr_t)(ptr))
#define cpu_to_le32(x) ((__le32)(x))

static u32 get_unaligned_le32(const void *p)
{
    u32 n;

    memcpy(&n, p, 4);
    return n;
}
'''
    unit += block(meta_h, 'struct dcp_display_metadata {') + ';\n'
    unit += block(meta_h, 'enum dcp_panel_gamut {') + ';\n'
    unit += block((base / 'dcp-panel-adt.h').read_text(), 'struct dcp_panel_adt {') + ';\n'
    unit += '\n'.join(line for line in (base / 'dcp-panel-adt.c').read_text().splitlines()
                      if not line.startswith('#include')) + '\n'
    unit += r'''
struct device_node {
    const char *gamut;
    int err;
};
struct device {
    struct device_node *of_node;
};
struct apple_dcp {
    struct device *dev;
    struct {
        enum dcp_panel_gamut gamut;
    } panel;
};

static int of_property_read_string(const struct device_node *np,
                                   const char *propname, const char **out)
{
    assert(!strcmp(propname, "apple,artwork-display-gamut"));
    if (!np || np->err) {
        *out = "P3";
        return np ? np->err : -EINVAL;
    }
    *out = np->gamut;
    return 0;
}
'''
    unit += block(iomfb_v27, 'static u32 dcp_v27_ideal_screen_space(') + '\n'
    unit += block(iomfb_v27, 'static bool trampoline_ideal_screen_space_v27(') + '\n'
    unit += 'static const u8 p3_adt[] = {%s};\n' % ','.join(map(str, p3_adt))
    unit += 'static const u8 srgb_adt[] = {%s};\n' % ','.join(map(str, srgb_adt))
    unit += 'static const u8 empty_adt[] = {%s};\n' % ','.join(map(str, empty_adt))
    unit += r'''
static u32 query_space(const char *dt_gamut, int dt_err,
                       enum dcp_panel_gamut adt_gamut)
{
    struct device_node node = { .gamut = dt_gamut, .err = dt_err };
    struct device dev = { .of_node = &node };
    struct apple_dcp dcp = { .dev = &dev, .panel = { .gamut = adt_gamut } };
    __le32 out = 0xffffffffU;

    assert(trampoline_ideal_screen_space_v27(&dcp, 0, &out, NULL));
    return (u32)out;
}

int main(void)
{
    struct dcp_panel_adt p3 = { 0 };
    struct dcp_panel_adt srgb = { 0 };
    struct dcp_panel_adt absent = { 0 };

    assert(!dcp_panel_adt_parse(p3_adt, sizeof(p3_adt), &p3));
    assert(p3.gamut == DCP_PANEL_GAMUT_DISPLAY_P3);
    assert(!dcp_panel_adt_parse(srgb_adt, sizeof(srgb_adt), &srgb));
    assert(srgb.gamut == DCP_PANEL_GAMUT_SRGB);
    assert(!dcp_panel_adt_parse(empty_adt, sizeof(empty_adt), &absent));
    assert(absent.gamut == DCP_PANEL_GAMUT_UNSPECIFIED);

    /* Explicit DT property always overrides ADT panel gamut. */
    assert(query_space("sRGB", 0, p3.gamut) == 1);
    assert(query_space("P3", 0, srgb.gamut) == 2);
    assert(query_space("P3", 0, absent.gamut) == 2);
    assert(query_space("AdobeRGB", 0, p3.gamut) == 3);
    assert(query_space("AdobeRGB", 0, absent.gamut) == 3);
    assert(query_space("Rec2020", 0, p3.gamut) == 1);

    /* Absent DT property falls back to parsed ADT gamut. */
    assert(query_space(NULL, -EINVAL, p3.gamut) == 2);
    assert(query_space(NULL, -EINVAL, srgb.gamut) == 1);
    assert(query_space(NULL, -EINVAL, absent.gamut) == 1);

    /* Direct helper boundary checks. */
    assert(dcp_v27_ideal_screen_space("sRGB", DCP_PANEL_GAMUT_DISPLAY_P3) == 1);
    assert(dcp_v27_ideal_screen_space("P3", DCP_PANEL_GAMUT_SRGB) == 2);
    assert(dcp_v27_ideal_screen_space("AdobeRGB", DCP_PANEL_GAMUT_UNSPECIFIED) == 3);
    assert(dcp_v27_ideal_screen_space(NULL, DCP_PANEL_GAMUT_DISPLAY_P3) == 2);
    assert(dcp_v27_ideal_screen_space(NULL, DCP_PANEL_GAMUT_SRGB) == 1);
    assert(dcp_v27_ideal_screen_space(NULL, DCP_PANEL_GAMUT_UNSPECIFIED) == 1);
    return 0;
}
'''
    return unit
