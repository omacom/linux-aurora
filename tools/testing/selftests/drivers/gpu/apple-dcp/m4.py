# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""M4 request compatibility and shared appledrm integration regressions.

The immutable request fixture is generated from the previous working C driver,
not the implementation under test. Transport, MMIO and DRM core are not emulated.
"""
import base64
import copy
import hashlib
import json
import struct
import subprocess
import zlib
from pathlib import Path

from common import apple_function, block, run_unit

HERE = Path(__file__).resolve().parent
APPLE = Path('drivers/gpu/drm/apple')
HEADERS = ('dcp-m4-profile.h', 'dcp-m4-frame.h', 'dcp-m4-protocol.h')

PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>
#include <errno.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define U64_MAX UINT64_MAX
#define BIT(n) (1U << (n))
#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1) / (d))
#define check_add_overflow(a, b, d) __builtin_add_overflow(a, b, d)
#define check_mul_overflow(a, b, d) __builtin_mul_overflow(a, b, d)
#define DRM_FORMAT_XRGB8888 0x34325258U
#define DRM_FORMAT_ARGB8888 0x34325241U
#define DRM_FORMAT_XRGB2101010 0x30335258U
#define DRM_FORMAT_ARGB2101010 0x30335241U
#define DRM_FORMAT_MOD_LINEAR 0ULL
#define DRM_FORMAT_MOD_APPLE_INTERCHANGE ((0x0cULL << 56) | 3)
static inline unsigned long roundup_pow_of_two(unsigned long n) {
    return n <= 1 ? 1 : 1UL << (64 - __builtin_clzl(n - 1));
}
static inline void put_unaligned_le16(u16 x, void *p) {
    u8 *b = p; b[0] = x; b[1] = x >> 8;
}
static inline void put_unaligned_le32(u32 x, void *p) {
    u8 *b = p; for (unsigned i = 0; i < 4; i++) b[i] = x >> (8 * i);
}
static inline void put_unaligned_le64(u64 x, void *p) {
    u8 *b = p; for (unsigned i = 0; i < 8; i++) b[i] = x >> (8 * i);
}
static inline u32 get_unaligned_le32(const void *p) {
    const u8 *b = p; return (u32)b[0] | ((u32)b[1] << 8) |
        ((u32)b[2] << 16) | ((u32)b[3] << 24);
}
static inline u32 get_unaligned_be32(const void *p) {
    const u8 *b = p; return (u32)b[3] | ((u32)b[2] << 8) |
        ((u32)b[1] << 16) | ((u32)b[0] << 24);
}
'''


def header_body(source):
    return '\n'.join(line for line in source.splitlines()
                     if not line.startswith('#include ')) + '\n'


def production(root):
    return (PREFIX + ''.join(header_body((root / APPLE / p).read_text()) for p in HEADERS) +
            'const struct dcp_m4_abi *dcp_m4_abi = &dcp_m4_abi_26_6_2;\n'
            'const struct dcp_m4_panel *dcp_m4_panel = &dcp_m4_panel_j713;\n')


def request_golden(root, output):
    fixture = json.loads((HERE / 'm4-fixtures/wire-golden.json').read_text())
    expected = zlib.decompress(base64.b64decode(fixture['zlib_base64']))
    assert len(expected) == fixture['bytes']
    assert hashlib.sha256(expected).hexdigest() == fixture['sha256']
    # Deliberate common-DRM policy change: logical blanking is black. The old
    # lab driver used a purple diagnostic background. Keep its fixture intact
    # and allow only these two documented four-byte field replacements.
    expected = bytearray(expected)
    for case in (2, 9):
        offset = case * 0x1bd8 + 0x154
        assert expected[offset:offset + 4] == bytes.fromhex('602040ff')
        expected[offset:offset + 4] = bytes.fromhex('000000ff')
    cases = (HERE / 'm4-fixtures/wire-cases.c').read_text()
    assert hashlib.sha256(cases.encode()).hexdigest() == fixture['cases_sha256']
    actual_path = output / 'm4-requests.bin'
    unit = production(root) + cases
    digest = run_unit('m4-wire-golden', unit, output, ((str(actual_path),),),
                      extra=('-Wno-unused-function', '-Wno-unused-const-variable'))
    actual = actual_path.read_bytes()
    assert len(actual) == len(expected), (len(actual), len(expected))
    if actual != expected:
        first = next(i for i, pair in enumerate(zip(actual, expected)) if pair[0] != pair[1])
        raise AssertionError('M4 request wire drift at byte %#x: got %#x expected %#x' %
                             (first, actual[first], expected[first]))
    # The fixture covers primary XRGB/ARGB, blanking, 0/120/500 nits,
    # primary+cursor, cursor-only, cursor removal, and blanking with a cursor.
    return digest, len(expected)


def golden_check(root, output):
    digest, size = request_golden(root, output)
    (output / 'm4-wire-golden.json').write_text(json.dumps({
        'passed': True, 'cases': 10, 'bytes': size,
        'translation_unit_sha256': digest, 'hardware_access': False,
        'fixture_sha256': hashlib.sha256((HERE / 'm4-fixtures/wire-golden.json').read_bytes()).hexdigest(),
        'intentional_compatibility_changes': ['Opaque black background for two blank requests, field 0x154 only'],
    }, indent=2) + '\n')


def protocol(root):
    return production(root) + r'''
static void completion(void)
{
    u8 reply[12] = {0};
    for (unsigned order = 0; order < 2; order++) {
        struct dcp_m4_swap_state swap = {0};
        assert(!dcp_m4_swap_begin(&swap, 17));
        assert(!dcp_m4_swap_take_completion(&swap));
        if (order) assert(!dcp_m4_swap_record_reply(&swap, reply, sizeof(reply)));
        else assert(!dcp_m4_swap_record_done(&swap, 17));
        assert(!dcp_m4_swap_take_completion(&swap));
        if (order) assert(!dcp_m4_swap_record_done(&swap, 17));
        else assert(!dcp_m4_swap_record_reply(&swap, reply, sizeof(reply)));
        assert(dcp_m4_swap_take_completion(&swap) == 1);
        assert(!dcp_m4_swap_take_completion(&swap));
        assert(!dcp_m4_swap_begin(&swap, 18));
        assert(dcp_m4_swap_record_done(&swap, 17) == -EPROTO);
        assert(dcp_m4_swap_record_reply(&swap, reply, sizeof(reply)) == -EPROTO);
        assert(dcp_m4_swap_take_completion(&swap) == -EPROTO);
        assert(dcp_m4_swap_begin(&swap, 19) == -EPROTO);
    }
    struct dcp_m4_swap_state busy = {0};
    assert(!dcp_m4_swap_begin(&busy, 1));
    assert(dcp_m4_swap_begin(&busy, 2) == -EBUSY);
    assert(dcp_m4_swap_take_completion(&busy) == -EBUSY);
    struct dcp_m4_swap_state duplicate = {0};
    assert(!dcp_m4_swap_begin(&duplicate, 1));
    assert(!dcp_m4_swap_record_reply(&duplicate, reply, sizeof(reply)));
    assert(dcp_m4_swap_record_reply(&duplicate, reply, sizeof(reply)) == -EPROTO);
    struct dcp_m4_swap_state malformed = {0};
    assert(!dcp_m4_swap_begin(&malformed, 1));
    reply[5] = 1;
    assert(dcp_m4_swap_record_reply(&malformed, reply, sizeof(reply)) == -EPROTO);
    assert(!dcp_m4_swap_submit_reply((u8[12]){0}, 12));
    assert(dcp_m4_swap_submit_reply(reply, 11) == -EMSGSIZE);
    puts("PASS two independent swap receipts, exact ID, one completion and sticky failures");
}

static void routes(void)
{
    struct dcp_m4_packet packet;
    u64 word, ack;
    u16 length, offset;
    assert(!dcp_m4_init_word(0x12340000, &word));
    assert(word == 0x123400000040ULL);
    assert(dcp_m4_init_word(0, &word) == -EINVAL);
    assert(dcp_m4_init_word(0x12340001, &word) == -EINVAL);
    word = (64ULL << 48) | ((u64)DCP_M4_READY_HASH << 16) | 0x101;
    assert(dcp_m4_ready(word));
    assert(dcp_m4_ready_notification(word, true, 0) == 1);
    assert(dcp_m4_ready_notification(word, false, 0) == -EPROTO);
    assert(dcp_m4_ready_notification(word, true, word) == -EPROTO);
    assert(!dcp_m4_ready(word ^ (1ULL << 16)));
    assert(!dcp_m4_ready_notification(0, false, 0));
    for (unsigned remote = 0; remote < 2; remote++) {
        u64 route = 2 | ((u64)remote << 8);
        assert(!dcp_m4_decode_word(route | (64ULL << 16) | (128ULL << 32), &packet));
        assert(packet.offset == 64 && packet.length == 128 && packet.remote == remote);
        assert(dcp_m4_packet_offset(&packet, false) == (remote ? 0x20040 : 0x40));
        assert(dcp_m4_packet_offset(&packet, true) == (remote ? 0x40040 : 0x60040));
        assert(!dcp_m4_callback_ack(&packet, &ack));
        assert(ack == (0x42U | (remote << 8)));
        assert(!dcp_m4_nested_offset(&packet, remote, 12, &offset) && offset == 192);
        assert(!dcp_m4_nested_offset(&packet, !remote, 12, &offset) && !offset);
        assert(!dcp_m4_decode_word(route | 0x40, &packet));
        assert(packet.reply && dcp_m4_packet_offset(&packet, false) == -EINVAL);
        assert(dcp_m4_decode_word(route | 0x40 | (64ULL << 16), &packet) == -EPROTO);
        assert(dcp_m4_decode_word(route | (1ULL << 16) | (12ULL << 32), &packet) == -EMSGSIZE);
        assert(dcp_m4_decode_word(route | (0x7fc0ULL << 16) | (65ULL << 32), &packet) == -EMSGSIZE);
    }
    assert(dcp_m4_decode_word(2 | (1ULL << 48) | (12ULL << 32), &packet) == -EPROTO);
    assert(dcp_m4_decode_word(0x202 | (12ULL << 32), &packet) == -EPROTO);
    assert(!dcp_m4_decode_word(0x302 | (12ULL << 32), &packet));
    assert(!dcp_m4_callback_ack(&packet, &ack) && ack == 0x342);
    assert(!dcp_m4_packet_size(0, 0, &length) && length == 12);
    assert(!dcp_m4_packet_size(0x7ff4, 0, &length) && length == 0x8000);
    assert(dcp_m4_packet_size(0x7ff4, 1, &length) == -EMSGSIZE);
    assert(dcp_m4_packet_size(UINT32_MAX, 0, &length) == -EMSGSIZE);
    u8 bytes[32] = {'7','5','4','A'};
    packet = (struct dcp_m4_packet){.length=32};
    put_unaligned_le32(8, bytes + 4); put_unaligned_le32(12, bytes + 8);
    assert(!dcp_m4_decode_packet(bytes, sizeof(bytes), &packet));
    assert(packet.tag == 0x37353441 && packet.input_size == 8 && packet.output_size == 12);
    put_unaligned_le32(13, bytes + 8);
    assert(dcp_m4_decode_packet(bytes, sizeof(bytes), &packet) == -EMSGSIZE);
    put_unaligned_le32(12, bytes + 8); bytes[3] = 'X';
    assert(dcp_m4_decode_packet(bytes, sizeof(bytes), &packet) == -EPROTO);
    for (unsigned stream = 0; stream < 4; stream++) {
        word = 0x302 | ((u64)stream << 10) | (12ULL << 32);
        assert(!dcp_m4_decode_word_ext(word, &packet));
        assert(dcp_m4_packet_offset(&packet, true) == (int)(0x40000 + stream * 0x8000));
        assert(!dcp_m4_callback_ack(&packet, &ack));
        assert(ack == (0x342U | (stream << 10)));
    }
    /* Out of band: stream 1 for the AP packet, its reply and its callbacks. */
    assert(dcp_m4_decode_word(0x402 | (12ULL << 32), &packet) == -EPROTO);
    assert(!dcp_m4_decode_word_oob(0x402 | (64ULL << 16) | (36ULL << 32), &packet));
    assert(packet.stream == 1 && packet.offset == 64 && !packet.reply);
    assert(dcp_m4_packet_offset(&packet, false) == 0x8040);
    assert(dcp_m4_packet_offset(&packet, true) == 0x68040);
    assert(!dcp_m4_callback_ack(&packet, &ack) && ack == 0x442);
    assert(!dcp_m4_nested_offset(&packet, false, 12, &offset) && offset == 128);
    assert(!dcp_m4_decode_word_oob(0x442, &packet) && packet.reply && packet.stream == 1);
    assert(!dcp_m4_decode_word_oob(2 | (12ULL << 32), &packet) && !packet.stream);
    assert(dcp_m4_decode_word_oob(0x802 | (12ULL << 32), &packet) == -EPROTO);
    assert(dcp_m4_decode_word_oob(0xc02 | (12ULL << 32), &packet) == -EPROTO);
    packet = (struct dcp_m4_packet){.stream = 2, .length = 12};
    assert(dcp_m4_packet_offset(&packet, false) == -EINVAL);
    puts("PASS READY identity, bounded packet parsing, nested offset and callback routing");
}

static void surfaces(void)
{
    u8 bytes[0x1bd8], unchanged[0x1bd8];
    struct dcp_m4_frame frame = {
        .dva=0x10000004000ULL, .backing_size=0x4000000,
        .width=2560, .height=1664, .stride=10240, .format=DCP_M4_XRGB8888,
    };
    memset(bytes, 0xa5, sizeof(bytes)); memcpy(unchanged, bytes, sizeof(bytes));
    assert(dcp_m4_swap_encode(bytes, sizeof(bytes)-1, 1, &frame, false, 0) == -EINVAL);
    assert(!memcmp(bytes, unchanged, sizeof(bytes)));
    assert(dcp_m4_swap_encode(bytes, sizeof(bytes), 0, &frame, false, 0) == -EINVAL);
    assert(!memcmp(bytes, unchanged, sizeof(bytes)));
    assert(dcp_m4_swap_encode(bytes, sizeof(bytes), 1, &frame, true, 501) == -EINVAL);
    assert(!memcmp(bytes, unchanged, sizeof(bytes)));
    /* The panel profile bounds the level: every level its backlight offers encodes. */
    const struct dcp_m4_panel *panels[] = {
        &dcp_m4_panel_j713, &dcp_m4_panel_j715, &dcp_m4_panel_j604,
    };
    for (unsigned i = 0; i < sizeof(panels) / sizeof(panels[0]); i++) {
        u8 level[0x1bd8];
        struct dcp_m4_frame panel = {
            .dva=0x10000004000ULL, .backing_size=0x4000000,
            .width=panels[i]->panel_width, .height=panels[i]->panel_height,
            .stride=panels[i]->panel_width * 4, .format=DCP_M4_XRGB8888,
        };
        dcp_m4_panel = panels[i];
        assert(!dcp_m4_swap_encode(level, sizeof(level), 1, &panel, true,
                                   dcp_m4_panel->brightness_max));
        assert(dcp_m4_swap_encode(level, sizeof(level), 1, &panel, true,
                                  dcp_m4_panel->brightness_max + 1) == -EINVAL);
    }
    dcp_m4_panel = &dcp_m4_panel_j713;
    frame.dva++; assert(dcp_m4_frame_check(&frame) == -EINVAL); frame.dva--;
    frame.stride++; assert(dcp_m4_frame_check(&frame) == -EINVAL); frame.stride--;
    frame.backing_size=10240*1664-1; assert(dcp_m4_frame_check(&frame) == -EINVAL);
    frame.backing_size=0x4000000;
    frame.width--; assert(dcp_m4_frame_check(&frame) == -EINVAL); frame.width++;
    assert(!dcp_m4_frame_check(&frame));
    struct dcp_m4_frame ext = {
        .dva=0x10000004000ULL, .backing_size=0x4000000,
        .width=3840, .height=2160, .stride=15360, .format=DCP_M4_XRGB8888,
    };
    assert(!dcp_m4_frame_check_ext(&ext));
    ext.width=5120; ext.height=2160; ext.stride=20480;
    ext.backing_size=(u64)ext.stride*ext.height;
    assert(!dcp_m4_frame_check_ext(&ext));
    ext.height=2880; ext.backing_size=(u64)ext.stride*ext.height;
    assert(!dcp_m4_frame_check_ext(&ext));
    ext.backing_size--; assert(dcp_m4_frame_check_ext(&ext) == -EINVAL); ext.backing_size++;
    ext.width=5121; ext.stride=20544; ext.backing_size=(u64)ext.stride*ext.height;
    assert(dcp_m4_frame_check_ext(&ext) == -EINVAL);
    ext.width=5120; ext.height=2881; ext.stride=20480; ext.backing_size=(u64)ext.stride*ext.height;
    assert(dcp_m4_frame_check_ext(&ext) == -EINVAL);
    ext.width=0; ext.height=2160; assert(dcp_m4_frame_check_ext(&ext) == -EINVAL);
    u64 start=0, length=0;
    assert(!dcp_m4_extent_add(&start, &length, DCP_M4_SCANOUT_BASE, 0x4000));
    assert(!dcp_m4_extent_add(&start, &length, DCP_M4_SCANOUT_BASE+0x4000, 0x4000));
    assert(!dcp_m4_direct_extent(start, length, 0x8000));
    assert(dcp_m4_extent_add(&start, &length, DCP_M4_SCANOUT_BASE+0xc000, 0x4000) == -ERANGE);
    assert(dcp_m4_direct_extent(DCP_M4_SCANOUT_BASE-0x4000, 0x8000, 1) == -ERANGE);
    assert(dcp_m4_direct_extent(DCP_M4_SCANOUT_BASE+DCP_M4_SCANOUT_SIZE-0x4000,
                                  0x8000, 1) == -ERANGE);
    assert(dcp_m4_direct_extent(start, length, 0x8001) == -ERANGE);
    start=0; length=0;
    assert(dcp_m4_extent_add(&start, &length, UINT64_MAX-3, 4) == -ERANGE);
    struct dcp_m4_frame cursor = {.dva=0x10000008000ULL, .backing_size=0x4000,
        .width=64, .height=64, .stride=256, .format=DCP_M4_ARGB8888};
    struct dcp_m4_upper upper={.frame=&cursor,.index=3,.x=2496,.y=1600};
    assert(!dcp_m4_upper_check(&upper));
    upper.x++; assert(dcp_m4_upper_check(&upper) == -EINVAL); upper.x--;
    cursor.width=31; assert(dcp_m4_upper_check(&upper) == -EINVAL); cursor.width=64;
    cursor.format=DCP_M4_XRGB8888; assert(dcp_m4_upper_check(&upper) == -EINVAL);
    upper.frame=NULL; assert(!dcp_m4_upper_check(&upper));
    upper.index=4; assert(dcp_m4_upper_check(&upper) == -EINVAL);
    puts("PASS prepublication rejection, DMA aperture/extent bounds and cursor constraints");
}

static void deadline(void)
{
    struct dcp_m4_frame frame = {.dva=DCP_M4_SCANOUT_BASE, .backing_size=0x4000000,
        .width=2560, .height=1664, .stride=10240, .format=DCP_M4_XRGB8888};
    u8 bytes[DCP_M4_SWAP_SIZE], plain[DCP_M4_SWAP_SIZE];
    assert(!dcp_m4_swap_encode(plain, sizeof(plain), 7, &frame, false, 0));
    memcpy(bytes, plain, sizeof(bytes));
    dcp_m4_swap_set_deadline(bytes, 120);
    for (size_t i = 0; i < sizeof(bytes); i++) {
        bool field = i < 0x10 || (i >= 0x30 && i < 0x38);
        assert(bytes[i] == (field && (i % 8) == 0 ? 120 : plain[i]));
    }
    dcp_m4_swap_set_deadline(bytes, 0);
    assert(!memcmp(bytes, plain, sizeof(bytes)));
    puts("PASS swap deadline: timestamp types 1, 2 and 7 only");
}

int main(void) { completion(); routes(); surfaces(); deadline(); return 0; }
'''


def notch(root):
    # A notch-free frame (dcp-notch.h) on the J713 panel profile: 64 rows
    # shorter, scanned out 64 rows down; the full frame stays at row 0.
    return production(root) + r'''
int main(void)
{
    static unsigned char swap[0x1bd8];
    struct dcp_m4_frame f;
    u64 dva = 0x10000100000ULL, size = 0x2000000;

    assert(!dcp_m4_direct_frame_at(&f, dva, size, 2560, 1600, 10240, false, 64));
    assert(f.dst_y == 64 && f.height == 1600);
    assert(!dcp_m4_swap_encode_full(swap, sizeof(swap), 7, true, &f, NULL, 0, false, 0,
                                    dcp_m4_frame_check));
    /* Source w,h then destination x,y,w,h of surface 0. */
    assert(get_unaligned_le32(swap + 0xb4) == 2560 && get_unaligned_le32(swap + 0xb8) == 1600);
    assert(get_unaligned_le32(swap + 0x10c) == 0 && get_unaligned_le32(swap + 0x110) == 64);
    assert(get_unaligned_le32(swap + 0x114) == 2560 && get_unaligned_le32(swap + 0x118) == 1600);

    assert(!dcp_m4_direct_frame(&f, dva, size, 2560, 1664, 10240, false) && f.dst_y == 0);
    assert(!dcp_m4_swap_encode_full(swap, sizeof(swap), 8, true, &f, NULL, 0, false, 0,
                                    dcp_m4_frame_check));
    assert(get_unaligned_le32(swap + 0x110) == 0 && get_unaligned_le32(swap + 0x118) == 1664);

    /* Frame and offset must cover the panel exactly, within the notch bound. */
    assert(dcp_m4_direct_frame(&f, dva, size, 2560, 1600, 10240, false) == -EINVAL);
    assert(dcp_m4_direct_frame_at(&f, dva, size, 2560, 1600, 10240, false, 63) == -EINVAL);
    assert(dcp_m4_direct_frame_at(&f, dva, size, 2560, 1664, 10240, false, 64) == -EINVAL);
    assert(dcp_m4_direct_frame_at(&f, dva, size, 2560, 1500, 10240, false, 164) == -EINVAL);
    /* An external frame has no notch. */
    f = (struct dcp_m4_frame){ .dva = dva, .backing_size = size, .width = 1920, .height = 1080,
                               .stride = 7680, .format = DCP_M4_XRGB8888 };
    assert(!dcp_m4_frame_check_ext(&f));
    f.dst_y = 1;
    assert(dcp_m4_frame_check_ext(&f) == -EINVAL);
    return 0;
}
'''


def plane(root):
    source = (root / APPLE / 'plane.c').read_text()
    present = header_body((root / APPLE / 'iomfb_m4_present.h').read_text())
    atomic = block(source, 'static int apple_plane_atomic_check_v26_6(')
    return production(root) + r'''
#define DRM_PLANE_NO_SCALING (1U << 16)
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define PTR_ERR(p) ((intptr_t)(p))
struct drm_format_info { u32 format; unsigned num_planes; };
struct drm_gem_object { u64 size; };
struct drm_gem_dma_object { struct drm_gem_object base; u64 dma_addr; };
struct drm_framebuffer {
    const struct drm_format_info *format;
    u64 modifier;
    u32 offsets[4], pitches[4], width, height;
    struct drm_gem_dma_object *dma;
};
struct drm_crtc {};
struct drm_plane_state {
    struct drm_framebuffer *fb;
    struct drm_crtc *crtc;
    u32 src_x, src_y, src_w, src_h, crtc_w, crtc_h;
    int crtc_x, crtc_y;
    bool visible;
};
struct drm_plane {};
struct drm_crtc_state { struct { u32 hdisplay, vdisplay; } mode; bool active; };
struct drm_atomic_commit {
    struct drm_plane_state *plane;
    struct drm_crtc_state *crtc;
    int crtc_error;
};
static struct drm_gem_dma_object *drm_fb_dma_get_gem_obj(struct drm_framebuffer *fb, unsigned plane)
{ assert(plane == 0); return fb->dma; }
static struct drm_plane_state *drm_atomic_get_new_plane_state(struct drm_atomic_commit *s, struct drm_plane *p)
{ (void)p; return s->plane; }
static struct drm_crtc_state *drm_atomic_get_crtc_state(struct drm_atomic_commit *s, struct drm_crtc *crtc)
{ assert(crtc == s->plane->crtc); return s->crtc_error ? (void *)(intptr_t)s->crtc_error : s->crtc; }
static unsigned checks;
static int helper_error;
static int drm_atomic_helper_check_plane_state(struct drm_plane_state *plane,
    struct drm_crtc_state *crtc, int min, int max, bool position, bool disabled)
{
    assert(plane && crtc);
    assert(min == DRM_PLANE_NO_SCALING && max == DRM_PLANE_NO_SCALING);
    assert(!position && disabled);
    checks++;
    return helper_error;
}
''' + present + '\n' + atomic + r'''
int main(void)
{
    struct drm_format_info format = {.format=DRM_FORMAT_XRGB8888,.num_planes=1};
    struct drm_gem_dma_object obj={.dma_addr=0x10000100000ULL,.base={.size=0x2000000}};
    struct drm_framebuffer fb={.format=&format,.width=2560,.height=1664,
        .pitches={10240},.modifier=DRM_FORMAT_MOD_LINEAR,.dma=&obj};
    struct drm_crtc crtc;
    struct drm_plane plane;
    struct drm_plane_state ps={.fb=&fb,.crtc=&crtc,.src_w=2560U<<16,.src_h=1664U<<16,
        .crtc_w=2560,.crtc_h=1664,.visible=true};
    struct drm_crtc_state cs={.mode={.hdisplay=2560,.vdisplay=1664},.active=true};
    struct drm_atomic_commit state={.plane=&ps,.crtc=&cs};
    struct dcp_m4_frame frame;
    assert(!apple_plane_atomic_check_v26_6(&plane,&state));
    assert(checks==1);
    assert(!iomfb_m4_plane_frame(&ps,2560,1664,&frame));
    assert(frame.dva==obj.dma_addr && frame.backing_size==obj.base.size);
    assert(frame.width==2560 && frame.height==1664 && frame.stride==10240);
    assert(frame.format==DCP_M4_XRGB8888);
    format.format=DRM_FORMAT_ARGB8888;
    assert(!apple_plane_atomic_check_v26_6(&plane,&state));
    assert(!iomfb_m4_plane_frame(&ps,2560,1664,&frame) && frame.format==DCP_M4_ARGB8888);
    format.format=DRM_FORMAT_XRGB8888;
    #define REJECT(change,restore) do { change; assert(apple_plane_atomic_check_v26_6(&plane,&state)<0); restore; } while(0)
    REJECT(ps.fb=NULL,ps.fb=&fb);
    REJECT(format.num_planes=2,format.num_planes=1);
    REJECT(fb.offsets[0]=64,fb.offsets[0]=0);
    REJECT(fb.modifier=1,fb.modifier=0);
    REJECT(format.format=0,format.format=DRM_FORMAT_XRGB8888);
    REJECT(ps.src_x=1,ps.src_x=0);
    REJECT(ps.src_y=1,ps.src_y=0);
    REJECT(ps.src_w--,ps.src_w++);
    REJECT(ps.src_h--,ps.src_h++);
    REJECT(ps.crtc_x=1,ps.crtc_x=0);
    REJECT(ps.crtc_y=-1,ps.crtc_y=0);
    REJECT(ps.crtc_w--,ps.crtc_w++);
    REJECT(ps.crtc_h--,ps.crtc_h++);
    REJECT(fb.width--,fb.width++);
    REJECT(fb.height--,fb.height++);
    REJECT(fb.pitches[0]++,fb.pitches[0]--);
    REJECT(obj.base.size=10240*1664-1,obj.base.size=0x2000000);
    REJECT(obj.dma_addr++,obj.dma_addr--);
    REJECT(obj.dma_addr=0x4000,obj.dma_addr=0x10000100000ULL);
    REJECT(obj.dma_addr=DCP_M4_SCANOUT_BASE+DCP_M4_SCANOUT_SIZE-0x4000,
           obj.dma_addr=0x10000100000ULL);
    REJECT(fb.dma=NULL,fb.dma=&obj);
    puts("PASS actual common plane callback enforces qualified linear DMA GEM and full-panel geometry");
    unsigned before=checks;
    ps.crtc=NULL;
    assert(!apple_plane_atomic_check_v26_6(&plane,&state) && checks==before);
    ps.crtc=&crtc;
    state.crtc_error=-ENOMEM;
    assert(apple_plane_atomic_check_v26_6(&plane,&state)==-ENOMEM && checks==before);
    state.crtc_error=0;
    helper_error=-ERANGE;
    assert(apple_plane_atomic_check_v26_6(&plane,&state)==-ERANGE && checks==before+1);
    helper_error=0;
    ps.visible=false; ps.fb=NULL;
    assert(apple_plane_atomic_check_v26_6(&plane,&state)==-EINVAL);
    cs.active=false;
    assert(!apple_plane_atomic_check_v26_6(&plane,&state));
    puts("PASS detached/disabled states, active invisible rejection, DRM-core errors and no-scaling helper policy");
    return 0;
}
'''


def prepare(root):
    source = (root / APPLE / 'plane.c').read_text()
    hw = (root / APPLE / 'dcp-internal.h').read_text()
    queue = (root / APPLE / 'iomfb.c').read_text()
    return PREFIX + r'''
#include <stdlib.h>
struct drm_framebuffer { unsigned refs; };
enum { DCP_IOMFB_METHODS_DEFAULT, DCP_IOMFB_METHODS_H17G, DCP_IOMFB_METHODS_H17P_EXTERNAL };
enum { DCP_V27_VARIANT_COMMON, DCP_V27_VARIANT_H17P };
enum { UNQUEUED, DCP_FIRMWARE_H17P, DCP_FIRMWARE_V_27_0 };
struct apple_dcp_hw_data { int iomfb_method_profile, v27_variant; bool external_processor; };
struct apple_dcp { bool v26_6; int fw_compat; struct apple_dcp_hw_data hw; };
struct drm_crtc { struct apple_dcp *dcp; };
struct drm_atomic_commit;
struct drm_plane_state {
    struct drm_framebuffer *fb;
    struct drm_crtc *crtc;
    struct drm_atomic_commit *state;
};
struct drm_atomic_commit { struct drm_plane_state *old; };
struct drm_plane {};
struct dcp_fb_reference { struct drm_framebuffer *fb; };
struct apple_plane_state {
    struct drm_plane_state base;
    struct dcp_fb_reference *retirement;
};
#define to_apple_plane_state(s) ((struct apple_plane_state *)(s))
#define to_apple_crtc(c) (c)
static struct apple_dcp *platform_get_drvdata(struct apple_dcp *p) { return p; }
static bool iomfb_is_m4(struct apple_dcp *dcp) { return dcp->v26_6; }
''' + block(hw, 'static inline bool dcp_hw_is_h17p_external(') + '\n' + block(queue, 'bool iomfb_uses_queue(') + r'''
static unsigned prepare_calls, allocations, frees;
static int prepare_error;
static bool fail_alloc;
static void *allocate(size_t size) { allocations++; return fail_alloc ? NULL : calloc(1,size); }
#define kzalloc_obj(x) allocate(sizeof(x))
static void kfree(void *p) { assert(p); frees++; free(p); }
static void drm_framebuffer_get(struct drm_framebuffer *fb) { fb->refs++; }
static void drm_framebuffer_put(struct drm_framebuffer *fb) { assert(fb->refs); fb->refs--; }
static int drm_gem_plane_helper_prepare_fb(struct drm_plane *p, struct drm_plane_state *s)
{ assert(p && s); prepare_calls++; return prepare_error; }
static struct drm_plane_state *drm_atomic_get_old_plane_state(struct drm_atomic_commit *s, struct drm_plane *p)
{ assert(p); return s->old; }
''' + block(source, 'static void apple_plane_cleanup_fb(') + '\n' + block(source, 'static int apple_plane_prepare_fb(') + r'''
int main(void)
{
    struct drm_plane plane;
    struct apple_dcp dcp={.v26_6=true};
    struct drm_crtc crtc={.dcp=&dcp};
    struct drm_framebuffer fb1={.refs=1},fb2={.refs=1};
    struct drm_plane_state old={.fb=&fb1,.crtc=&crtc};
    struct drm_atomic_commit state={.old=&old};
    struct apple_plane_state next={.base={.fb=&fb2,.crtc=&crtc,.state=&state}};
    assert(!apple_plane_prepare_fb(&plane,&next.base));
    assert(prepare_calls==1 && !allocations && !next.retirement && fb1.refs==1);
    prepare_error=-EIO;
    assert(apple_plane_prepare_fb(&plane,&next.base)==-EIO);
    assert(prepare_calls==2 && !allocations && !next.retirement);
    prepare_error=0;
    dcp.v26_6=false;
    assert(!apple_plane_prepare_fb(&plane,&next.base));
    assert(prepare_calls==3 && allocations==1 && next.retirement && fb1.refs==2);
    assert(next.retirement->fb==&fb1);
    apple_plane_cleanup_fb(&plane,&next.base);
    assert(!next.retirement && fb1.refs==1 && frees==1);
    apple_plane_cleanup_fb(&plane,&next.base);
    assert(frees==1);
    fail_alloc=true;
    assert(apple_plane_prepare_fb(&plane,&next.base)==-ENOMEM && fb1.refs==1);
    fail_alloc=false;
    next.base.fb=&fb1;
    assert(!apple_plane_prepare_fb(&plane,&next.base) && !next.retirement);
    state.old=NULL;
    assert(!apple_plane_prepare_fb(&plane,&next.base) && !next.retirement);
    assert(prepare_calls==6);
    /* Only the queued H17P external path owns its own scanout snapshots here. */
    state.old=&old;
    next.base.fb=&fb2;
    dcp.hw.iomfb_method_profile=DCP_IOMFB_METHODS_H17P_EXTERNAL;
    dcp.fw_compat=DCP_FIRMWARE_H17P;
    unsigned before=allocations;
    assert(!apple_plane_prepare_fb(&plane,&next.base));
    assert(prepare_calls==7 && allocations==before && !next.retirement && fb1.refs==1);
    dcp.fw_compat=UNQUEUED;
    assert(!apple_plane_prepare_fb(&plane,&next.base));
    assert(next.retirement && next.retirement->fb==&fb1 && fb1.refs==2);
    apple_plane_cleanup_fb(&plane,&next.base);
    dcp.hw.iomfb_method_profile=DCP_IOMFB_METHODS_DEFAULT;
    dcp.fw_compat=DCP_FIRMWARE_V_27_0;
    dcp.hw.v27_variant=DCP_V27_VARIANT_H17P;
    /* The internal panel shares the variant. */
    assert(!apple_plane_prepare_fb(&plane,&next.base));
    assert(next.retirement && next.retirement->fb==&fb1 && fb1.refs==2);
    apple_plane_cleanup_fb(&plane,&next.base);
    assert(!next.retirement && fb1.refs==1 && prepare_calls==9 && frees==3);
    dcp.hw.external_processor=true;
    fail_alloc=true;
    assert(!apple_plane_prepare_fb(&plane,&next.base));
    assert(!next.retirement && fb1.refs==1 && prepare_calls==10 && allocations==4);
    prepare_error=-EIO;
    assert(apple_plane_prepare_fb(&plane,&next.base)==-EIO);
    prepare_error=0;
    fail_alloc=false;
    dcp.hw.v27_variant=DCP_V27_VARIANT_COMMON;
    assert(!apple_plane_prepare_fb(&plane,&next.base));
    assert(next.retirement && next.retirement->fb==&fb1 && fb1.refs==2);
    apple_plane_cleanup_fb(&plane,&next.base);
    assert(!next.retirement && fb1.refs==1 && prepare_calls==12 && frees==4);
    puts("PASS v26_6 keeps real GEM producer preparation without redundant old-FB retirement");
    puts("PASS legacy retirement keeps its reference, cleanup and allocation error behavior");
    puts("PASS queued H17P external retirement on the legacy profile and firmware 27 variant");
    return 0;
}
'''


def dart(root):
    source = (root / 'drivers/iommu/apple-dart-dcp.h').read_text()
    return PREFIX + r'''
struct device_node { const char *compatible[3]; };
static bool of_device_is_compatible(struct device_node *node,const char *name)
{
    if(!node) return false;
    for(unsigned i=0;i<3;i++)
        if(node->compatible[i] && !strcmp(node->compatible[i],name)) return true;
    return false;
}
''' + block(source, 'static bool apple_dart_j713_scanout_node(') + r'''
int main(void)
{
    struct device_node canonical={{"apple,t8132-display-subsystem"}};
    struct device_node legacy={{"apple,t8132-display-diagnostics"}};
    struct device_node multi={{"vendor,other","apple,t8132-display-subsystem"}};
    struct device_node foreign={{"apple,t6030-display-diagnostics"}};
    struct device_node typo={{"apple,t8132-display-subsystems"}};
    struct device_node generic={{"apple,display-subsystem"}};
    struct device_node empty={0};
    assert(apple_dart_j713_scanout_node(&canonical));
    assert(apple_dart_j713_scanout_node(&legacy));
    assert(apple_dart_j713_scanout_node(&multi));
    assert(!apple_dart_j713_scanout_node(&foreign));
    assert(!apple_dart_j713_scanout_node(&typo));
    assert(!apple_dart_j713_scanout_node(&generic));
    assert(!apple_dart_j713_scanout_node(&empty));
    assert(!apple_dart_j713_scanout_node(NULL));
    puts("PASS actual shared DART consumer predicate accepts canonical+legacy identities and rejects foreign nodes");
    return 0;
}
'''


def gate(root):
    """The physical power-down and power-up of the internal DCP: their order,
    the providers asked before the first step, and a late firmware message."""
    backend = (root / APPLE / 'iomfb_m4.c').read_text()
    return PREFIX + r'''
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define container_of(p,t,m) ((t *)((char *)(p) - __builtin_offsetof(t,m)))
#define le32_to_cpu(x) (x)
#define dev_dbg(...) ((void)0)
#define dev_err(d,...) ((void)(d),(void)fprintf(stderr,__VA_ARGS__))
#define spin_lock_irqsave(p,f) do { (void)(p); (f)=0; } while(0)
#define spin_unlock_irqrestore(p,f) do { (void)(p); (void)(f); } while(0)
typedef u32 __le32;
typedef int64_t s64;
typedef s64 ktime_t;
static ktime_t clock_ns;
static ktime_t ktime_get(void) { return clock_ns += 1000; }
static s64 ktime_us_delta(ktime_t later,ktime_t earlier) { return (later-earlier)/1000; }
struct device { int unused; };
struct platform_device { struct device dev; };
struct apple_rtkit { int unused; };
struct work_struct { int unused; };
struct delayed_work { struct work_struct work; };
#define to_delayed_work(w) container_of(w,struct delayed_work,work)
struct apple_dcp { bool quiescing; };
struct dcp_m4_frame { u64 dva; };
struct dcp_m4_transaction { unsigned calls; };
struct iomfb_m4;
struct dcp_m4_runtime { struct iomfb_m4 *dcp; unsigned count; };
struct iomfb_m4 {
    struct apple_dcp *owner;
    struct device *dev;
    struct platform_device *piodma;
    struct apple_rtkit *rtkit;
    struct dcp_m4_runtime *runtime;
    int lock,state_lock,error;
    struct dcp_m4_transaction transaction;
    struct dcp_m4_frame active_frame;
    void *active_fb;
    bool ctm_set,ctm_pending;
    bool adapt_active,adapt_pending;
    bool gate_capable,gated,display_off,powered_off;
    struct delayed_work gate_work;
    u64 gate_cycles;
    s64 gate_off_us,gate_on_us;
};
static unsigned power_gate_ms;
static struct iomfb_m4 *the_dcp;
/* Every step taken, in order. */
static char steps[512];
static void trace(const char *s) { strcat(steps,s); strcat(steps," "); }
static int refuse;		/* the provider check that refuses (1..5), or 0 */
static bool late_word;		/* a DCP message arrives during the idle handshake */
static void mutex_lock(int *l) { assert(!*l); *l=1; }
static void mutex_unlock(int *l) { assert(*l==1); *l=0; }
static void lockdep_assert_held(int *l) { assert(*l==1); }
static void dcp_m4_failed(struct iomfb_m4 *dcp,int error) { if(!dcp->error) dcp->error=error; }
static int dcp_m4_runtime_live(struct dcp_m4_runtime *r) { return r->dcp->error; }
static int dcp_m4_runtime_call(void *cookie,unsigned int method,bool remote,
    const void *input,u32 input_size,void *output,u32 output_size)
{
    char name[16];
    (void)cookie; (void)remote; (void)input; (void)input_size;
    snprintf(name,sizeof(name),"A%u",method); trace(name);
    if(output) memset(output,0,output_size);
    if(method==412) { assert(output_size==4); put_unaligned_le32(1,output); }
    return 0;
}
static int dcp_m4_runtime_drain(struct dcp_m4_runtime *r,unsigned budget)
{ (void)r; (void)budget; trace("drain"); return 0; }
static int apple_rtkit_idle(struct apple_rtkit *rtk) { (void)rtk; trace("idle"); return 0; }
static void apple_rtkit_hold_rx(struct apple_rtkit *rtk) { (void)rtk; trace("hold"); }
static int apple_rtkit_poll(struct apple_rtkit *rtk) { (void)rtk; trace("poll"); return 0; }
static void apple_rtkit_flush_rx(struct apple_rtkit *rtk)
{ (void)rtk; trace("flush"); if(late_word) the_dcp->runtime->count++; }
static int iomfb_m4_cpu_run(struct iomfb_m4 *dcp,bool run) { (void)dcp; trace(run?"run":"stop"); return 0; }
static int iomfb_m4_cpu_start(void *data) { return iomfb_m4_cpu_run(data,true); }
static int apple_rtkit_wake_retained(struct apple_rtkit *rtk,int (*start)(void *),void *ctx)
{ (void)rtk; trace("wake"); return start(ctx); }
static bool dcp_dev(struct device *dev) { return dev==the_dcp->dev; }
static int apple_dart_dcp_power_check(struct device *dev) { return refuse==(dcp_dev(dev)?1:2)?-EAGAIN:0; }
static int apple_pmp_j713_display_check_release(struct device *dev) { (void)dev; return refuse==3?-ETIMEDOUT:0; }
static int apple_pmc_interface_consumer_check(struct device *dev) { (void)dev; return refuse==4?-ENODEV:0; }
static int apple_pmgr_ps_consumer_check(struct device *dev) { (void)dev; return refuse==5?-EBUSY:0; }
static int apple_dart_dcp_power_off(struct device *dev) { trace(dcp_dev(dev)?"dart-off":"piodma-off"); return 0; }
static int apple_dart_dcp_power_on(struct device *dev) { trace(dcp_dev(dev)?"dart-on":"piodma-on"); return 0; }
static int apple_pmp_j713_display_put(struct device *dev) { (void)dev; trace("pmp-put"); return 0; }
static int apple_pmp_j713_display_get(struct device *dev) { (void)dev; trace("pmp-get"); return 0; }
static int apple_pmc_interface_consumer_off(struct device *dev) { (void)dev; trace("pmc-off"); return 0; }
static int apple_pmc_interface_consumer_on(struct device *dev) { (void)dev; trace("pmc-on"); return 0; }
static int apple_pmgr_ps_consumer_off(struct device *dev) { (void)dev; trace("pmgr-off"); return 0; }
static int apple_pmgr_ps_consumer_on(struct device *dev) { (void)dev; trace("pmgr-on"); return 0; }
''' + '\n'.join(block(backend, name) for name in (
        'static int iomfb_m4_gate_check(', 'static int iomfb_m4_power_gate(',
        'static void iomfb_m4_matrix_lost(', 'static int iomfb_m4_power_ungate(', 'static void iomfb_m4_gate_work(')) + r'''
int main(void)
{
    struct apple_dcp owner={0};
    struct device dev={0};
    struct platform_device piodma={{0}};
    struct apple_rtkit rtk={0};
    struct iomfb_m4 dcp={.owner=&owner,.dev=&dev,.piodma=&piodma,.rtkit=&rtk,
                         .gate_capable=true,.display_off=true};
    struct dcp_m4_runtime r={.dcp=&dcp};

    dcp.runtime=&r; the_dcp=&dcp;
    /* Turned off after the blank: the queued power-down does nothing. */
    iomfb_m4_gate_work(&dcp.gate_work.work);
    assert(!steps[0] && !dcp.gated);
    /* Wanted: the whole power-down, in its order. */
    power_gate_ms=1000;
    iomfb_m4_gate_work(&dcp.gate_work.work);
    assert(!strcmp(steps,"A500 drain idle hold stop poll flush dart-off piodma-off "
                         "pmp-put pmc-off pmgr-off "));
    assert(dcp.gated && !dcp.error && dcp.gate_cycles==1 && !dcp.lock);

    /* The power-up, in macOS's order: domains, PMP vote, PMC enables, DARTs, CPU. */
    steps[0]=0; dcp.lock=1;
    assert(!iomfb_m4_power_ungate(&dcp));
    assert(!strcmp(steps,"pmgr-on pmp-get pmc-on dart-on piodma-on wake run A414 A412 "));
    assert(!dcp.gated && !dcp.error);

    /* A provider that cannot take part now: no step at all, and no failure. */
    for(refuse=1;refuse<=5;refuse++) {
        steps[0]=0;
        assert(iomfb_m4_power_gate(&dcp)<0);
        assert(!steps[0] && !dcp.gated && !dcp.error);
    }
    refuse=0;

    /* A message from the idle handshake: failed with nothing powered down. */
    steps[0]=0; late_word=true;
    assert(iomfb_m4_power_gate(&dcp)==-EBUSY);
    assert(!strcmp(steps,"A500 drain idle hold stop poll flush "));
    assert(!dcp.gated && dcp.error==-EBUSY);
    dcp.lock=0;
    puts("PASS the power-down and power-up keep their order, a refusing provider changes nothing, "
         "and a late message fails before anything is powered down");
    return 0;
}
'''


def ext_wake(root):
    """The stop and retained wake of an external DCP: the firmware keeps its
    AFK session, so the DPTX ports stay and the wake waits for no announcement."""
    backend = (root / APPLE / 'iomfb_m4.c').read_text()
    afk_src = (root / APPLE / 'afk.c').read_text()
    return PREFIX + r'''
#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define dev_dbg(...) ((void)0)
#define dev_info(...) ((void)0)
#define dev_warn(...) ((void)0)
#define dev_err(d,...) ((void)(d),(void)fprintf(stderr,__VA_ARGS__))
#define spin_lock_irqsave(p,f) do { (void)(p); (f)=0; } while(0)
#define spin_unlock_irqrestore(p,f) do { (void)(p); (void)(f); } while(0)
#define lockdep_assert_held(l) ((void)(l))
#define DCP_M4_EXT_AFK_SLOTS 33
typedef u32 __le32;
typedef int64_t s64;
typedef s64 ktime_t;
static ktime_t clock_ns;
static ktime_t ktime_get(void) { return clock_ns += 1000; }
static s64 ktime_us_delta(ktime_t later,ktime_t earlier) { return (later-earlier)/1000; }
struct device { int unused; };
struct apple_rtkit { int unused; };
struct apple_dart_cio { int unused; };
#define AFK_RX_RING_SIZE 16
#define RBEP_TYPE (0xffffULL << 48)
#define RBEP_GETBUF 0x80
#define RBEP_RECV 0x85
#define RBEP_WAIT_FOR_SPACE 0x8a
#define FIELD_GET(mask, reg) (((reg) & (mask)) >> __builtin_ctzll(mask))
#define FIELD_PREP(mask, val) (((u64)(val) << __builtin_ctzll(mask)) & (mask))
#define IS_ERR_OR_NULL(p) (!(p))
#define dma_rmb() do {} while (0)
#define dma_wmb() do {} while (0)
#define le32_to_cpu(x) (x)
#define cpu_to_le32(x) (x)
#define atomic_read_acquire(p) (*(p))
static bool work_busy(int *w) { return *w != 0; }
static bool afk_ring_ptrs_valid(u32 rptr, u32 wptr, u32 bufsz, u32 stride) {
    return bufsz && stride && rptr < bufsz && wptr < bufsz && !(rptr % stride) && !(wptr % stride);
}
struct apple_dcp_afkep {
    int lock;
    bool rx_failed;
    u64 rx_ring[AFK_RX_RING_SIZE];
    u32 rx_head, rx_count, rx_admitted;
    u32 tx_active;
    int sleep_jobs;
    struct { bool received; } compact_rx;
    int service_work;
    struct { bool ready; u32 *rptr, *wptr; u32 bufsz, stride; } rxbfr;
};
struct dptx_port { bool enabled,connected; void *service; };
struct apple_dcp { bool t8132_release_late; struct dptx_port dptxport[2]; struct apple_dcp_afkep *dptxep; };
struct dcp_m4_runtime { unsigned head, count; int received; bool ext_qn, qualified; };
static void reinit_completion(int *c) { *c = 0; }
struct iomfb_m4 {
    struct apple_dcp *owner;
    struct device *dev;
    struct apple_rtkit *rtkit;
    struct dcp_m4_runtime *runtime;
    struct apple_dcp_afkep *probe_ep[32];
    struct apple_dart_cio *ext_darts[2];
    void *ext_avserv;
    int lock,state_lock,error;
    struct { unsigned calls; } transaction;
    bool gated,ext_stopped,ext_idle_stopped,ext_dart_down;
    u64 gate_cycles;
    s64 gate_off_us,gate_on_us;
};
static char steps[512];
static void trace(const char *s) { strcat(steps,s); strcat(steps," "); }
static bool tx_open=true,rx_open=true,wake_fails,late_afk_deferred,late_afk_worker,pmgr_is_off_val=true;
static int pmgr_off_ret,pmgr_on_ret;
static unsigned afk_rx_checks,late_msg_count,dart_off_fail_at,dart_off_calls,dart_on_calls[2];
static bool dart_changed[2],dart_restored[2];
static struct apple_dart_cio *g_darts[2];
static struct dcp_m4_runtime *g_runtime;
static void dcp_m4_failed(struct iomfb_m4 *d,int error) { if(!d->error) d->error=error; }
static int dcp_m4_runtime_live(struct dcp_m4_runtime *r) { (void)r; return 0; }
static int dcp_m4_runtime_health(struct dcp_m4_runtime *r) { (void)r; return 0; }
static int dcp_m4_runtime_call(struct dcp_m4_runtime *r,unsigned method,bool remote,
    const void *in,u32 in_size,void *out,u32 out_size)
{ (void)r;(void)remote;(void)in;(void)in_size;(void)out;(void)out_size; assert(method==500); trace("A500"); return 0; }
static int dcp_m4_runtime_drain(struct dcp_m4_runtime *r,unsigned n) { (void)r;(void)n; return 0; }
static void dcp_m4_ext_reset_swap_state(struct dcp_m4_runtime *r) { (void)r; }
static struct apple_dcp_afkep *iomfb_m4_ext_afk_ep(struct iomfb_m4 *d,unsigned i) { return i==32?d->owner->dptxep:d->probe_ep[i]; }
static int iomfb_m4_ext_afk_pause_tx(struct iomfb_m4 *d,unsigned *n) { (void)d; tx_open=false; *n=DCP_M4_EXT_AFK_SLOTS; return 0; }
static int iomfb_m4_ext_afk_open_tx(struct iomfb_m4 *d,unsigned n,bool ungate) { (void)n; tx_open=true; if(ungate) d->gated=false; return 0; }
static int iomfb_m4_ext_afk_recheck(struct iomfb_m4 *d) { (void)d; return 0; }
static int iomfb_m4_ext_afk_rx_check(struct iomfb_m4 *d,bool allow_deferred) {
    (void)d;
    afk_rx_checks++;
    if (afk_rx_checks >= 2) {
        if (late_afk_worker) return -EBUSY;
        if (late_afk_deferred && !allow_deferred) return -EBUSY;
    }
    return 0;
}
static void iomfb_m4_ext_afk_pause_rx(struct iomfb_m4 *d) { (void)d; rx_open=false; }
static void iomfb_m4_ext_afk_discard_rx(struct iomfb_m4 *d) { (void)d; trace("rx-discard"); }
static void iomfb_m4_ext_afk_resume_rx(struct iomfb_m4 *d,bool replay) { (void)d; assert(replay); rx_open=true; }
static void afk_compact_orphans_drop(struct apple_dcp_afkep *e) { (void)e; }
static void afk_compact_rx_reset(struct apple_dcp_afkep *e) { (void)e; }
static void afk_flush_rx(struct apple_dcp_afkep *e) { (void)e; }
static int apple_rtkit_idle(struct apple_rtkit *r) { (void)r; trace("idle"); return 0; }
static void apple_rtkit_hold_rx(struct apple_rtkit *r) { (void)r; }
static void apple_rtkit_resume_rx(struct apple_rtkit *r) { (void)r; }
static int apple_rtkit_poll(struct apple_rtkit *r) { (void)r; return 0; }
static void apple_rtkit_flush_rx(struct apple_rtkit *r) {
    (void)r;
    if (late_msg_count && g_runtime) {
        g_runtime->count = late_msg_count;
        g_runtime->head = 3;
        g_runtime->received = 1;
        late_msg_count = 0;
    }
}
static int iomfb_m4_cpu_run(struct iomfb_m4 *d,bool run) { (void)d; trace(run?"run":"stop"); return 0; }
static int iomfb_m4_cpu_start(void *d) { return iomfb_m4_cpu_run(d,true); }
static int apple_rtkit_wake_retained(struct apple_rtkit *r,int (*start)(void *),void *ctx)
{ (void)r; assert(!rx_open && !tx_open); trace("wake"); return wake_fails?-ETIMEDOUT:start(ctx); }
static int apple_pmgr_ps_consumer_check(struct device *d) { (void)d; return 0; }
static int apple_pmgr_ps_consumer_off(struct device *d) { (void)d; trace("cpu-off"); return pmgr_off_ret; }
static int apple_pmgr_ps_consumer_on(struct device *d) { (void)d; trace("cpu-on"); return pmgr_on_ret; }
static bool apple_pmgr_ps_consumer_is_off(struct device *d) { (void)d; return pmgr_is_off_val; }
static int apple_dart_cio_prepare(struct apple_dart_cio *d) { (void)d; return 0; }
static int apple_dart_cio_prepare_runtime(struct apple_dart_cio *d) { (void)d; return 0; }
static int iomfb_m4_ext_dart_off(struct apple_dart_cio *d) {
    int idx = (d == g_darts[1]) ? 1 : 0;
    dart_off_calls++;
    trace("dart-off");
    if (dart_off_fail_at && dart_off_calls == dart_off_fail_at)
        return -EBUSY;
    dart_changed[idx] = true;
    dart_restored[idx] = false;
    return 0;
}
static int apple_dart_cio_on(struct apple_dart_cio *d) {
    int idx = (d == g_darts[1]) ? 1 : 0;
    dart_on_calls[idx]++;
    dart_restored[idx] = true;
    trace("dart-on");
    return 0;
}
static int apple_dart_cio_finish(struct apple_dart_cio *d) {
    int idx = (d == g_darts[1]) ? 1 : 0;
    int ret = (dart_changed[idx] && !dart_restored[idx]) ? -EIO : 0;
    dart_changed[idx] = false;
    dart_restored[idx] = false;
    return ret;
}
''' + '\n'.join(block(afk_src, name) for name in (
        'static bool afk_pause_rx_workers_busy_locked(',
        'int afk_pause_rx_quiescent(',
        'void afk_discard_rx_ring(')) + '\n' + '\n'.join(block(backend, name) for name in (
        'static int iomfb_m4_ext_reset_finish(', 'static int iomfb_m4_ext_stop(',
        'static int iomfb_m4_ext_start(')) + r'''
int main(void)
{
    struct apple_dcp_afkep ep={0};
    struct apple_dcp owner={.dptxep=&ep,.dptxport[0]={.enabled=true,.service=&ep}};
    struct device dev={0};
    struct apple_rtkit rtk={0};
    struct apple_dart_cio darts[2]={{0}};
    struct dcp_m4_runtime r={0};
    struct iomfb_m4 dcp={.owner=&owner,.dev=&dev,.rtkit=&rtk,.runtime=&r,
                         .ext_darts={&darts[0],&darts[1]},.ext_dart_down=true};

    /* Idle, then a deep sleep: no service is announced during either wake. */
    for(int runtime=1;runtime>=0;runtime--) {
        steps[0]=0;
        r.qualified=true;
        assert(!iomfb_m4_ext_stop(&dcp,runtime));
        assert(!strcmp(steps,"A500 idle stop dart-off dart-off cpu-off "));
        assert(dcp.ext_stopped && dcp.gated && dcp.ext_idle_stopped==runtime && !tx_open);
        /* Its DARTs went off: it runs again only after a full check. */
        assert(!r.qualified);
        assert(owner.dptxport[0].enabled && owner.dptxport[0].service==&ep);
        steps[0]=0;
        assert(!iomfb_m4_ext_start(&dcp,runtime));
        assert(!strcmp(steps,"cpu-on dart-on dart-on rx-discard wake run "));
        assert(!dcp.ext_stopped && !dcp.gated && !dcp.ext_idle_stopped && !dcp.error);
        assert(owner.dptxport[0].enabled && owner.dptxport[0].service==&ep);
        assert(tx_open && rx_open);
    }
    g_runtime = &r;
    g_darts[0] = &darts[0];
    g_darts[1] = &darts[1];

    /* Deep sleep allows unadmitted deferred AFK words buffered while rx_paused. */
    steps[0]=0; afk_rx_checks=0; late_afk_deferred=true;
    r.qualified=true;
    assert(!iomfb_m4_ext_stop(&dcp,false));
    assert(!strcmp(steps,"A500 idle stop dart-off dart-off cpu-off "));
    assert(afk_rx_checks==2 && dcp.ext_stopped && dcp.gated && !dcp.error);
    steps[0]=0; late_afk_deferred=false;
    assert(!iomfb_m4_ext_start(&dcp,false));
    assert(!strcmp(steps,"cpu-on dart-on dart-on rx-discard wake run "));
    assert(!dcp.ext_stopped && !dcp.gated && !dcp.error && tx_open && rx_open);

    /* Deep sleep aborts without touching DARTs or PMGR if an AFK worker is busy. */
    steps[0]=0; afk_rx_checks=0; late_afk_worker=true;
    r.qualified=true;
    assert(iomfb_m4_ext_stop(&dcp,false)==-EBUSY);
    assert(!strcmp(steps,"A500 idle stop dart-on dart-on "));
    assert(!dcp.ext_stopped && dcp.gated && dcp.error==-EBUSY && !tx_open && !rx_open);
    dcp.error=0; dcp.gated=false; tx_open=rx_open=true; late_afk_worker=false;

    /* Runtime idle interrupted by late deferred AFK unwinds via CPU-domain reset. */
    steps[0]=0; afk_rx_checks=0; late_afk_deferred=true;
    r.qualified=true;
    assert(iomfb_m4_ext_stop(&dcp,true)==-EBUSY);
    assert(!strcmp(steps,"A500 idle stop dart-off dart-off cpu-off cpu-on dart-on dart-on rx-discard wake run "));
    assert(!dcp.ext_stopped && !dcp.gated && !r.qualified && !dcp.error && tx_open && rx_open);
    late_afk_deferred=false;

    /* Late runtime message unwinds via CPU-domain reset and clears stale RX queue. */
    steps[0]=0; afk_rx_checks=0; late_msg_count=2;
    r.qualified=true;
    assert(iomfb_m4_ext_stop(&dcp,false)==-EBUSY);
    assert(!strcmp(steps,"A500 idle stop dart-off dart-off cpu-off cpu-on dart-on dart-on rx-discard wake run "));
    assert(!r.count && !r.head && !r.received);
    assert(!dcp.ext_stopped && !dcp.gated && !r.qualified && !dcp.error && tx_open && rx_open);

    /* Unwind DART-off failure keeps PMGR on, restores first DART, and fails subsequent ext_start. */
    steps[0]=0; afk_rx_checks=0; late_afk_deferred=true; dart_off_calls=0; dart_off_fail_at=2;
    dart_on_calls[0]=dart_on_calls[1]=0;
    assert(iomfb_m4_ext_stop(&dcp,true)==-EBUSY);
    assert(!strcmp(steps,"A500 idle stop dart-off dart-off dart-on dart-on "));
    assert(dart_on_calls[0]==1 && dart_on_calls[1]==1);
    assert(dcp.error==-EBUSY && dcp.gated && !dcp.ext_stopped && !tx_open && !rx_open);
    assert(iomfb_m4_ext_start(&dcp,true)==-EBUSY);
    dcp.error=0; dcp.gated=false; tx_open=rx_open=true; late_afk_deferred=false; dart_off_fail_at=0;

    /* Normal-path firmware DART failure uses the same unified failure policy. */
    steps[0]=0; afk_rx_checks=0; dart_off_calls=0; dart_off_fail_at=2;
    dart_on_calls[0]=dart_on_calls[1]=0;
    assert(iomfb_m4_ext_stop(&dcp,false)==-EBUSY);
    assert(!strcmp(steps,"A500 idle stop dart-off dart-off dart-on dart-on "));
    assert(dart_on_calls[0]==1 && dart_on_calls[1]==1 && dcp.error==-EBUSY && dcp.gated);
    assert(iomfb_m4_ext_start(&dcp,false)==-EBUSY);
    dcp.error=0; dcp.gated=false; tx_open=rx_open=true; dart_off_fail_at=0;

    /* Unwind PMGR off failure with is_off=false preserves pmgr_off_err and does not wake. */
    steps[0]=0; afk_rx_checks=0; late_afk_deferred=true; pmgr_off_ret=-EIO; pmgr_is_off_val=false;
    dart_on_calls[0]=dart_on_calls[1]=0;
    assert(iomfb_m4_ext_stop(&dcp,true)==-EIO);
    assert(!strcmp(steps,"A500 idle stop dart-off dart-off cpu-off cpu-on dart-on dart-on "));
    assert(dcp.error==-EIO && dcp.gated && !tx_open && !rx_open);
    dcp.error=0; dcp.gated=false; tx_open=rx_open=true; late_afk_deferred=false;
    pmgr_off_ret=0; pmgr_is_off_val=true;

    /* Unwind PMGR on failure does not touch DART restore while PMGR is off. */
    steps[0]=0; afk_rx_checks=0; late_afk_deferred=true; pmgr_on_ret=-ETIMEDOUT;
    dart_on_calls[0]=dart_on_calls[1]=0;
    assert(iomfb_m4_ext_stop(&dcp,true)==-ETIMEDOUT);
    assert(!strcmp(steps,"A500 idle stop dart-off dart-off cpu-off cpu-on "));
    assert(dart_on_calls[0]==0 && dart_on_calls[1]==0 && dcp.error==-ETIMEDOUT && dcp.gated);
    dcp.error=0; dcp.gated=false; tx_open=rx_open=true; late_afk_deferred=false; pmgr_on_ret=0;

    /* A wake that fails still ends the session. */
    afk_rx_checks=0;
    assert(!iomfb_m4_ext_stop(&dcp,true));
    wake_fails=true;
    assert(iomfb_m4_ext_start(&dcp,true)==-ETIMEDOUT);
    assert(dcp.error==-ETIMEDOUT && dcp.gated && !tx_open && !rx_open);

    /* Direct afk_pause_rx_quiescent() & afk_discard_rx_ring() checks from afk.c. */
    {
        u32 rptr = 0x40, wptr = 0x100;
        struct apple_dcp_afkep qep = {0};

        /* Unadmitted RBEP_RECV across ring wrap is allowed. */
        qep.rx_head = AFK_RX_RING_SIZE - 1;
        qep.rx_count = 2;
        qep.rx_admitted = 0;
        qep.rx_ring[AFK_RX_RING_SIZE - 1] = FIELD_PREP(RBEP_TYPE, RBEP_RECV);
        qep.rx_ring[0] = FIELD_PREP(RBEP_TYPE, RBEP_RECV);
        assert(afk_pause_rx_quiescent(&qep) == 0);

        /* Non-RBEP_RECV unadmitted doorbells (GETBUF / WAIT_FOR_SPACE) fail with -EBUSY. */
        qep.rx_ring[0] = FIELD_PREP(RBEP_TYPE, RBEP_GETBUF);
        assert(afk_pause_rx_quiescent(&qep) == -EBUSY);
        qep.rx_ring[0] = FIELD_PREP(RBEP_TYPE, RBEP_WAIT_FOR_SPACE);
        assert(afk_pause_rx_quiescent(&qep) == -EBUSY);
        qep.rx_ring[0] = FIELD_PREP(RBEP_TYPE, RBEP_RECV);

        /* Overflowed RX ring (rx_failed) fails with -EBUSY. */
        qep.rx_failed = true;
        assert(afk_pause_rx_quiescent(&qep) == -EBUSY);
        qep.rx_failed = false;

        /* afk_discard_rx_ring() advances rptr to wptr only when ready and valid. */
        qep.rxbfr.ready = false;
        qep.rxbfr.rptr = &rptr;
        qep.rxbfr.wptr = &wptr;
        qep.rxbfr.bufsz = 0x1000;
        qep.rxbfr.stride = 0x40;
        afk_discard_rx_ring(&qep);
        assert(rptr == 0x40);

        qep.rxbfr.ready = true;
        wptr = 0x2000; /* invalid: >= bufsz */
        afk_discard_rx_ring(&qep);
        assert(rptr == 0x40);

        wptr = 0x100;
        afk_discard_rx_ring(&qep);
        assert(rptr == 0x100);
    }

    puts("PASS an external DCP's DPTX ports stay across its stop and retained wake, idle or asleep");
    return 0;
}
'''


def ext_qualify(root):
    """An external DCP runs the full checks (its firmware DART walk) until one
    passes once it has started and runs, then only the failure latch, as the
    internal DCP after its KMS activation; a stop takes that away. With that,
    one direct swap in flight is the default."""
    backend = (root / APPLE / 'iomfb_m4.c').read_text()
    depth = '\n'.join(line for line in backend.splitlines()
                      if line.startswith(('#define DCP_M4_EXT_INFLIGHT',
                                          'static unsigned int t8132_ext_swap_depth =')))
    return PREFIX + depth + r'''
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define smp_load_acquire(p) (*(p))
struct iomfb_m4 { int error; bool external, gated, ext_stopped; };
struct dcp_m4_runtime { struct iomfb_m4 *dcp; bool done, qualified; };
static int checks, check_error;
static int dcp_m4_runtime_health(struct dcp_m4_runtime *r)
{ checks++; return r->dcp->error ?: check_error; }
''' + block(backend, 'static int dcp_m4_runtime_live(') + r'''
int main(void)
{
    struct iomfb_m4 internal = {0}, ext = { .external = true };
    struct dcp_m4_runtime ri = { .dcp = &internal, .done = true };
    struct dcp_m4_runtime r = { .dcp = &ext };

    /* The internal DCP is qualified by its KMS activation only. */
    assert(!dcp_m4_runtime_live(&ri) && !dcp_m4_runtime_live(&ri));
    assert(checks == 2 && !ri.qualified);

    /* An external one: not during its startup, nor while a check fails. */
    checks = 0;
    assert(!dcp_m4_runtime_live(&r) && checks == 1 && !r.qualified);
    r.done = true;
    check_error = -EIO;
    assert(dcp_m4_runtime_live(&r) == -EIO && checks == 2 && !r.qualified);
    check_error = 0;
    /* Gated or stopped, a check proves nothing about the run to come. */
    ext.gated = true;
    assert(!dcp_m4_runtime_live(&r) && !r.qualified);
    ext.gated = false;
    ext.ext_stopped = true;
    assert(!dcp_m4_runtime_live(&r) && !r.qualified);
    ext.ext_stopped = false;
    /* The first check that passes while it runs: then only the latch. */
    checks = 0;
    assert(!dcp_m4_runtime_live(&r) && checks == 1 && r.qualified);
    for (int i = 0; i < 1000; i++)
        assert(!dcp_m4_runtime_live(&r));
    assert(checks == 1);
    ext.error = -ETIMEDOUT;
    assert(dcp_m4_runtime_live(&r) == -ETIMEDOUT && checks == 1);
    ext.error = 0;
    /* After a stop (iomfb_m4_ext_stop() clears it), a full check again. */
    r.qualified = false;
    assert(!dcp_m4_runtime_live(&r) && checks == 2 && r.qualified);
    puts("PASS an external DCP is qualified by its first passing check while it runs, until it stops");
    /* Each flip event its own frame's by default; depth 2 stays settable. */
    assert(t8132_ext_swap_depth == 1 && DCP_M4_EXT_INFLIGHT == 2);
    puts("PASS external direct swaps default to one in flight, two allowed");
    return 0;
}
'''


def backend(root):
    """The actual present/blank and panel-matrix paths over a bounded mock transport."""
    backend = (root / APPLE / 'iomfb_m4.c').read_text()
    iomfb_h = (root / APPLE / 'iomfb.h').read_text()
    core = (root / 'drivers/gpu/drm/drm_color_mgmt.c').read_text()
    edr = (root / APPLE / 'dcp-edr.h').read_text()
    edr_helpers = '\n'.join(line for line in edr.splitlines()
                            if line.startswith(('#define DCP_EDR_UNITY', '#define DCP_EDR_STEP_UP')))
    for name in ('static inline u32 dcp_edr_target(', 'static inline u32 dcp_edr_next(',
                 'static inline u64 dcp_binary64_ratio('):
        edr_helpers += '\n' + block(edr, name)
    backlight = (root / APPLE / 'dcp_backlight.c').read_text()
    functions = '\n'.join(block(backlight, name) for name in (
        'bool dcp_backlight_active(', 'int dcp_backlight_dpms(',
        'int dcp_backlight_prepare(', 'bool dcp_backlight_complete(',
        'bool dcp_backlight_pending(', 'int dcp_backlight_try_resend(',
        'void dcp_backlight_reset_resend(', 'bool dcp_backlight_resend('))
    bl_wait = next(line for line in backend.splitlines()
                   if line.startswith('#define DCP_M4_BL_FLIP_WAIT_MS'))
    # The 14.7 panel's nits policy (an M3 internal panel) never runs here.
    if 'static bool dcp_backlight_presents_nits(' in backlight:
        functions = ('static bool iomfb_v14_7_panel_nits(struct apple_dcp *dcp) '
                     '{ (void)dcp; return false; }\n' +
                     block(backlight, 'static bool dcp_backlight_presents_nits(') +
                     '\n' + functions)
    # The panel LED trigger (apple::logo) is not part of the blank path under test.
    if 'static void dcp_panel_led_update(' in backlight:
        functions = ('static void dcp_panel_led_update(struct apple_dcp *dcp, bool lit) '
                     '{ (void)dcp; (void)lit; }\n' + functions)
    return production(root) + r'''
#include <ctype.h>
#include <stdarg.h>
#define S64_MAX INT64_MAX
#define min(x,y) ((x)<(y)?(x):(y))
#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))
#define clamp_t(t,v,lo,hi) ((t)(v) < (t)(lo) ? (t)(lo) : (t)(v) > (t)(hi) ? (t)(hi) : (t)(v))
#define dev_warn_ratelimited(d, ...) ((void)(d), (void)fprintf(stderr, __VA_ARGS__))
static u64 div_u64(u64 x,u32 y) { return x/y; }
static u64 mul_u32_u32(u32 x,u32 y) { return (u64)x*y; }
''' + header_body((root / APPLE / 'dcp_backlight.h').read_text()) + '\n' + \
        block(iomfb_h, 'struct iomfb_set_matrix_req {') + ' __attribute__((packed));\n' + \
        block(iomfb_h, 'struct iomfb_set_matrix_resp {') + ' __attribute__((packed));\n' + r'''
_Static_assert(sizeof(struct iomfb_set_matrix_req) == 80, "set_matrix request");
_Static_assert(sizeof(struct iomfb_set_matrix_resp) == 4, "set_matrix response");
#define DCP_FIRMWARE_H17P 1
#define DCP_FIRMWARE_V_27_0 3
#define DCP_IOMFB_METHODS_H17G 2
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define smp_mb() __sync_synchronize()
#define xchg(ptr, v) ({ __typeof__(*(ptr)) __old = *(ptr); *(ptr) = (v); __old; })
#define HZ 1000UL
static unsigned long jiffies = 10000UL;
#define time_after(a, b) ((long)((b) - (a)) < 0)
#define spin_lock_irqsave(p,f) do { (void)(p); (f)=0; } while(0)
#define spin_unlock_irqrestore(p,f) do { (void)(p); (void)(f); } while(0)
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
typedef u64 dma_addr_t;
typedef int64_t s64;
typedef s64 ktime_t;
#define KTIME_MIN INT64_MIN
#define max(x,y) ((x)>(y)?(x):(y))
#define BIT_ULL(n) (1ULL << (n))
#define WARN_ON(x) ((void)(x))
#define clamp_val(v, lo, hi) ((v) < (lo) ? (lo) : (v) > (hi) ? (hi) : (v))
struct drm_color_ctm { u64 matrix[9]; };
''' + block(core, 'u64 drm_color_ctm_s31_32_to_qm_n(') + '\n' + apple_function(root, 'dcp_ctm_to_fw') + r'''
struct device { void *drvdata; };
struct device_attribute { int unused; };
struct work_struct { int unused; };
struct delayed_work {
    struct work_struct work;
    bool pending;
    unsigned long delay;
    unsigned queues, mods, cancels;
};
#define to_delayed_work(w) container_of((w), struct delayed_work, work)
static void *dev_get_drvdata(struct device *dev) { return dev->drvdata; }
static int sysfs_emit(char *buf, const char *fmt, ...)
{
    va_list ap;
    int n;
    va_start(ap, fmt);
    n = vsnprintf(buf, 4096, fmt, ap);
    va_end(ap);
    return n;
}
/* What the firmware saw, in order: M set_matrix, P power-up, S swap. */
static char events[64];
static void event(char c)
{ size_t n=strlen(events); assert(n+1<sizeof(events)); events[n]=c; events[n+1]=0; }
static ktime_t clock_ns;
static ktime_t ktime_get(void) { return clock_ns += 1000; }
static s64 ktime_us_delta(ktime_t later,ktime_t earlier) { return (later-earlier)/1000; }
static s64 ktime_ms_delta(ktime_t later,ktime_t earlier) { return (later-earlier)/1000000; }
struct iomfb_m4;
struct apple_dcp {
    struct iomfb_m4 *v26_6;
    struct {
        struct dcp_backlight_state state;
        int lock;
        bool resent;
        unsigned long resent_at;
    } backlight;
    int fw_compat;
    struct { int iomfb_method_profile; } hw;
    struct { u32 peak_nits, edr_ceiling; } panel;
    u32 edr_hm, edr_sdr;
    bool output_edr, edr_restart, edr_bl_off, edr_sent, edr_ramping;
    bool quiescing;
};
struct drm_format_info { u32 format; unsigned num_planes; };
struct drm_framebuffer {
    const struct drm_format_info *format;
    u64 modifier;
    u32 width,height,pitches[4],offsets[4];
    unsigned refs;
};
struct dcp_m4_runtime { struct iomfb_m4 *dcp; void *wq; ktime_t swap_done_ts; };
struct iomfb_m4 {
    struct apple_dcp *owner;
    struct device *dev;
    struct dcp_m4_runtime *runtime;
    struct delayed_work backlight_work;
    bool bl_enable_resend;
    ktime_t last_flip;
    bool external;
    u64 ctm[9];
    bool ctm_set,ctm_pending;
    int lock,error;
    struct drm_framebuffer *active_fb,*uncertain_fb;
    struct dcp_m4_frame active_frame;
    u64 flips,blanks,brightness_swaps;
    struct work_struct adapt_work;
    s64 adapt[9];
    bool adapt_active,adapt_pending;
    bool powered_off;
    bool display_off;
    u64 display_off_cycles;
    s64 display_off_us,display_off_us_max,display_on_us,display_on_us_max;
    bool gate_capable,gated;
    struct delayed_work gate_work;
};
/* The power-down after a blank: its scheduling and the power-up before ON. */
static unsigned power_gate_ms,scheduled,cancelled,ungates,ungate_error,ons_at_ungate;
static unsigned adapt_queued;
#define system_dfl_wq ((void *)1)
static unsigned long msecs_to_jiffies(unsigned ms) { return ms; }
static bool queue_delayed_work(void *wq,struct delayed_work *dwork,unsigned long delay)
{
    (void)wq;
    if(dwork->pending) return false;
    dwork->pending=true; dwork->delay=delay; dwork->queues++;
    return true;
}
static bool mod_delayed_work(void *wq,struct delayed_work *dwork,unsigned long delay)
{
    if(wq==system_dfl_wq) { assert(delay==power_gate_ms); scheduled++; }
    dwork->pending=true; dwork->delay=delay; dwork->mods++;
    return true;
}
static bool cancel_delayed_work(struct delayed_work *dwork)
{
    bool was=dwork->pending;
    dwork->pending=false; dwork->cancels++; cancelled++;
    return was;
}
static bool queue_work(void *wq,struct work_struct *work)
{ (void)wq; (void)work; adapt_queued++; return true; }
static void mutex_lock(int *lock) { assert(!*lock); *lock=1; }
static void mutex_unlock(int *lock) { assert(*lock==1); *lock=0; }
static void lockdep_assert_held(int *lock) { assert(*lock==1); }
static bool iomfb_is_v14_7(struct apple_dcp *dcp) { (void)dcp; return false; }
static bool iomfb_is_m4(struct apple_dcp *dcp) { return dcp->v26_6!=NULL; }
static bool dcp_has_panel(struct apple_dcp *dcp) { return dcp && dcp->v26_6 && !dcp->v26_6->external; }
static void iomfb_m4_backlight_kick(struct apple_dcp *owner);
static void iomfb_m4_backlight_kick_defer(struct apple_dcp *owner);
static unsigned deferred_kicks;
static void dcp_backlight_kick(struct apple_dcp *dcp) { assert(dcp->v26_6); deferred_kicks++; }
static void drm_framebuffer_get(struct drm_framebuffer *fb) { fb->refs++; }
static void drm_framebuffer_put(struct drm_framebuffer *fb) { assert(fb->refs); fb->refs--; }
static void dcp_m4_failed(struct iomfb_m4 *dcp,int error) { if(!dcp->error) dcp->error=error; }
static unsigned cache_kicks;
static void iomfb_m4_idle_cache_kick(struct iomfb_m4 *dcp) { assert(dcp->lock==1); cache_kicks++; }
static void iomfb_m4_panel_power_off(struct iomfb_m4 *dcp);
static unsigned power_offs,power_ons;
static int dcp_m4_set_power_state(struct iomfb_m4 *dcp,bool on)
{
    assert(dcp->lock==1);
    if(on) { power_ons++; event('P'); }
    else {
        power_offs++;
        iomfb_m4_panel_power_off(dcp);
    }
    return 0;
}
/* The transport of set_matrix: the request as sent, the status to reply. */
static unsigned matrix_calls;
static u8 matrix_request[80];
static u32 matrix_status;
static int matrix_error;
static int dcp_m4_runtime_call(void *cookie,unsigned method,bool remote,const void *in,
    u32 in_size,void *out,u32 out_size)
{
    struct dcp_m4_runtime *r=cookie;
    assert(r->dcp->lock==1 && method==423 && !remote);
    assert(in_size==sizeof(matrix_request) && out_size==4);
    memcpy(matrix_request,in,in_size); matrix_calls++; event('M');
    /* A failed call fails the session, as dcp_m4_runtime_call_stream() does. */
    if(matrix_error) { dcp_m4_failed(r->dcp,matrix_error); return matrix_error; }
    put_unaligned_le32(matrix_status,out);
    return 0;
}
static int dcp_m4_runtime_live(struct dcp_m4_runtime *r) { return r->dcp->error; }
static int iomfb_m4_power_ungate(struct iomfb_m4 *dcp)
{
    assert(dcp->lock==1 && dcp->gated && dcp->display_off);
    ons_at_ungate=power_ons; ungates++;
    if(ungate_error) { dcp_m4_failed(dcp,ungate_error); return ungate_error; }
    dcp->gated=false;
    if(dcp->ctm_set) dcp->ctm_pending=true;
    if(dcp->adapt_active) dcp->adapt_pending=true;
    return 0;
}
static int iomfb_m4_check_frame(const struct dcp_m4_frame *f)
{ return dcp_m4_frame_check(f); }
static unsigned order,failure,publications;
static u32 carried_nits;
static bool carried_brightness;
static __attribute__((unused)) bool carried_edr_scale_flag,carried_edr_headroom_flag;
static __attribute__((unused)) u64 carried_edr_scale,carried_edr_headroom;
static bool inject_d594_in_swap;
static int dcp_m4_runtime_backlight_enable(void *cookie, bool enabled);
/*
 * When swap @id's D590 came in, as dcp_m4_runtime_swap_done() keeps it; with
 * forget_d590, a swap that completes without its time being kept.
 */
static bool forget_d590;
static ktime_t d590_at(u32 id) { return 5000000000LL+id*16666667LL; }
static void d590_done(struct dcp_m4_runtime *r,struct dcp_m4_swap_state *swap)
{
    assert(!dcp_m4_swap_record_done(swap,publications));
    if(!forget_d590) r->swap_done_ts=d590_at(publications);
}
#define min_t(t,a,b) min((t)(a),(t)(b))
#define clamp(v,lo,hi) clamp_val(v,lo,hi)
#define GENMASK_ULL(h,l) ((UINT64_MAX << (l)) & (UINT64_MAX >> (63 - (h))))
''' + edr_helpers + '\n' + block(backend, 'struct dcp_m4_edr_plan {') + ';\n' + \
        block(backend, 'static void dcp_m4_plan_edr(') + r'''
static int dcp_m4_runtime_swap_brightness(struct dcp_m4_runtime *r,
    const struct dcp_m4_frame *frame,bool brightness,u32 nits,const struct dcp_m4_edr_plan *edr)
{
    u8 bytes[0x1bd8],reply[12]={0};
    struct dcp_m4_swap_state swap={0};
    u32 before=r->dcp->owner->backlight.state.actual;
    assert(r->dcp->lock==1);
    event('S');
    if (!r->dcp->owner->output_edr && !r->dcp->owner->edr_hm && !r->dcp->owner->edr_sent)
        assert(!edr);
    bool encode = edr && edr->encode;
    assert(!dcp_m4_swap_encode(bytes,sizeof(bytes),++publications,frame,
                               !encode && brightness,encode ? 0 : nits));
    if (encode)
        dcp_m4_swap_set_edr(bytes, edr->bri_nits, edr->scale_f64,
                            edr->set_headroom, edr->headroom_f64,
                            edr->set_limit, edr->limit_f64);
    else if (edr && edr->clear_edr)
        dcp_m4_swap_clear_edr(bytes);
    assert(!dcp_m4_swap_begin(&swap,publications));
    carried_brightness=bytes[DCP_M4_SWAP_BL_UPDATE];
    carried_nits=encode ? edr->bri_nits : nits;
    carried_edr_scale_flag=bytes[DCP_M4_SWAP_EDR_SCALE_FLAG];
    carried_edr_headroom_flag=bytes[DCP_M4_SWAP_EDR_HEADROOM_FLAG];
    memcpy(&carried_edr_scale, bytes + DCP_M4_SWAP_EDR_SCALE, 8);
    memcpy(&carried_edr_headroom, bytes + DCP_M4_SWAP_EDR_HEADROOM, 8);
    if (inject_d594_in_swap) {
        inject_d594_in_swap = false;
        assert(!dcp_m4_runtime_backlight_enable(r, true));
    }
    if(order) assert(!dcp_m4_swap_record_reply(&swap,reply,sizeof(reply)));
    else d590_done(r,&swap);
    assert(!dcp_m4_swap_take_completion(&swap));
    assert(r->dcp->owner->backlight.state.actual==before);
    if(failure) return -ETIMEDOUT;
    if(order) d590_done(r,&swap);
    else assert(!dcp_m4_swap_record_reply(&swap,reply,sizeof(reply)));
    assert(dcp_m4_swap_take_completion(&swap)==1);
    return 0;
}
''' + functions + '\n' + bl_wait + '\n' + '\n'.join(block(backend, name) for name in (
        'static int dcp_m4_runtime_backlight_enable(',
        'static int iomfb_m4_swap(', 'static s64 iomfb_m4_adapt_clamp(',
        'static void iomfb_m4_matrix_lost(', 'static void iomfb_m4_panel_power_off(',
        'static void iomfb_m4_matrix(', 'static int iomfb_m4_send_matrix(',
        'bool iomfb_m4_has_ctm(', 'int iomfb_m4_set_ctm(', 'static void iomfb_m4_adapt_work(',
        'static ssize_t panel_adaptation_show(', 'static int iomfb_m4_parse_adaptation(',
        'static ssize_t panel_adaptation_store(',
        'int iomfb_m4_present_at(', 'int iomfb_m4_present(', 'int iomfb_m4_blank(',
        'static void iomfb_m4_backlight_work(', 'static void iomfb_m4_backlight_kick(',
        'static void iomfb_m4_backlight_kick_defer('))


def blank(root):
    return backend(root) + r'''
int main(void)
{
    for(order=0;order<2;order++) {
        unsigned kicks_before=deferred_kicks;
        struct drm_format_info fmt={.format=DRM_FORMAT_XRGB8888,.num_planes=1};
        struct drm_framebuffer fb={.format=&fmt,.width=2560,.height=1664,.pitches={10240},.refs=1};
        struct drm_framebuffer next=fb;
        struct apple_dcp owner={0};
        struct iomfb_m4 dcp={.owner=&owner};
        struct dcp_m4_runtime runtime={.dcp=&dcp};
        owner.v26_6=&dcp; dcp.runtime=&runtime;
        assert(!dcp_bl_init(&owner.backlight.state,500,true,120,false,0));
        assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
        assert(fb.refs==2 && dcp.active_fb==&fb && !dcp.uncertain_fb);
        assert(!dcp_backlight_dpms(&owner,false));
        assert(deferred_kicks==kicks_before+1 && owner.backlight.state.actual==120);
        unsigned offs_before=power_offs,ons_before=power_ons;
        /* No queued backlight worker has run: blank itself must carry zero. */
        assert(!iomfb_m4_blank(&owner));
        assert(carried_brightness && carried_nits==0 && owner.backlight.state.actual==0);
        assert(fb.refs==1 && !dcp.active_fb && !dcp.active_frame.dva && dcp.blanks==1);
        /* The blank powered the display down, once. */
        assert(dcp.display_off && dcp.display_off_cycles==1 && power_offs==offs_before+1);
        /* Powered down for system sleep: refused, no reference, session intact. */
        dcp.powered_off=true;
        assert(iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000)==-EAGAIN);
        assert(fb.refs==1 && !dcp.active_fb && !dcp.error);
        assert(dcp.display_off && power_ons==ons_before);
        dcp.powered_off=false;
        assert(!dcp_backlight_dpms(&owner,true));
        assert(deferred_kicks==kicks_before+2); /* This second kick is still deferred. */
        assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
        /* The first frame after the blank powered it back up. */
        assert(!dcp.display_off && power_ons==ons_before+1);
        /* Every shown frame restarts the idle-cache countdown. */
        assert(cache_kicks==2*order+2);
        assert(carried_brightness && carried_nits==120 && owner.backlight.state.actual==120);
        assert(fb.refs==2 && dcp.active_fb==&fb);
        failure=1;
        assert(iomfb_m4_present(&owner,&next,0x10000300000ULL,0x2000000)==-ETIMEDOUT);
        assert(dcp.active_fb==&fb && dcp.uncertain_fb==&next && fb.refs==2 && next.refs==2);
        assert(iomfb_m4_blank(&owner)==-ETIMEDOUT);
        assert(fb.refs==2 && next.refs==2 && dcp.active_fb==&fb && dcp.uncertain_fb==&next);
        failure=0;
    }
    /* Not opted in: a blank schedules no power-down; a frame still cancels one. */
    {
        struct drm_format_info fmt={.format=DRM_FORMAT_XRGB8888,.num_planes=1};
        struct drm_framebuffer fb={.format=&fmt,.width=2560,.height=1664,.pitches={10240},.refs=1};
        struct apple_dcp owner={0};
        struct iomfb_m4 dcp={.owner=&owner};
        struct dcp_m4_runtime runtime={.dcp=&dcp};
        unsigned c;
        owner.v26_6=&dcp; dcp.runtime=&runtime;
        assert(!dcp_bl_init(&owner.backlight.state,500,true,120,false,0));
        c=cancelled;
        assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
        assert(cancelled==c+1);
        assert(!iomfb_m4_blank(&owner) && scheduled==0);
        dcp.gate_capable=true;
        assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
        assert(!iomfb_m4_blank(&owner) && scheduled==0); /* power_gate_ms is 0 */

        /* Opted in: one power-down after the blank, after power_gate_ms. */
        power_gate_ms=1000;
        assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
        assert(!iomfb_m4_blank(&owner) && scheduled==1);
        /* Powered down: the next frame powers it up first, then setPowerState(1). */
        dcp.gated=true;
        unsigned ons=power_ons;
        assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
        assert(ungates==1 && ons_at_ungate==ons && power_ons==ons+1);
        assert(!dcp.gated && !dcp.display_off && dcp.active_fb==&fb);
        /* A failed power-up refuses the frame; the session is failed by it. */
        assert(!iomfb_m4_blank(&owner) && scheduled==2);
        dcp.gated=true; ungate_error=-EIO; ons=power_ons;
        assert(iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000)==-EIO);
        assert(ungates==2 && power_ons==ons && dcp.error==-EIO && dcp.display_off);
        assert(fb.refs==1 && !dcp.active_fb);
        ungate_error=0; power_gate_ms=0;
    }
    assert(!matrix_calls && !adapt_queued);
    puts("PASS DPMS-off blank carries zero before delayed work and completes only after both exact receipts");
    puts("PASS actual present/blank retain active+uncertain DMA framebuffer references across a missing receipt");
    puts("PASS a present while the display is powered off for sleep is refused without a reference");
    puts("PASS a blank powers the display down once, and the next frame powers it back up");
    return 0;
}
'''


def ctm(root):
    """The panel's colour matrix: when set_matrix goes out, what it carries, and its failures."""
    return backend(root) + r'''
#define NEG (1ULL << 63)
static u64 coefficient(int i)
{ u64 v=0; for(int b=7;b>=0;b--) v=v<<8|matrix_request[4+8*i+b]; return v; }
static void expect(const char *seen)
{ if(strcmp(events,seen)) printf("FAIL events %s, expected %s\\n",events,seen); assert(!strcmp(events,seen)); events[0]=0; }
int main(void)
{
    struct drm_format_info fmt={.format=DRM_FORMAT_XRGB8888,.num_planes=1};
    struct drm_framebuffer fb={.format=&fmt,.width=2560,.height=1664,.pitches={10240},.refs=1};
    struct apple_dcp owner={0};
    struct iomfb_m4 dcp={.owner=&owner};
    struct dcp_m4_runtime runtime={.dcp=&dcp};
    /* 4000 K-like: red kept, green and blue lowered, one negative term. */
    struct drm_color_ctm warm={{1ULL<<32,0,0, 0,0xc0000000ULL,0, NEG|0x10000000ULL,0,0x80000000ULL}};
    struct drm_color_ctm warmer=warm;
    ktime_t at=KTIME_MIN;
    order=1;
    owner.v26_6=&dcp; dcp.runtime=&runtime;
    for(unsigned i=0;i<9;i++) dcp.adapt[i]=(i%4==0)?(1LL<<32):0;
    assert(!dcp_bl_init(&owner.backlight.state,500,true,120,false,0));
    assert(iomfb_m4_has_ctm(&owner));

    /* No matrix asked for (every enable says color_mgmt_changed): nothing sent, no flip. */
    assert(!iomfb_m4_set_ctm(&owner,NULL,true,&at) && at==KTIME_MIN);
    assert(!iomfb_m4_set_ctm(&owner,NULL,false,NULL));
    /* A frame flips when its own swap's D590 came in. */
    assert(!iomfb_m4_present_at(&owner,&fb,0x10000100000ULL,0x2000000,0,&at));
    expect("S");
    assert(at==d590_at(publications));
    assert(!matrix_calls && !dcp.ctm_set);

    /* With a frame: the matrix, then that frame's swap, which alone flips. */
    at=KTIME_MIN;
    assert(!iomfb_m4_set_ctm(&owner,&warm,false,&at) && at==KTIME_MIN);
    assert(!matrix_calls && dcp.ctm_pending);
    assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
    expect("MS");
    assert(matrix_calls==1 && !dcp.ctm_pending);
    assert(get_unaligned_le32(matrix_request)==9);           /* location */
    assert(coefficient(0)==1ULL<<32 && coefficient(4)==0xc0000000ULL);
    assert(coefficient(6)==0xfffffffff0000000ULL);          /* -1/16, two's complement */
    assert(coefficient(8)==0x80000000ULL && !matrix_request[76]); /* not null */

    /* Unchanged (a brightness commit, say): not sent again, alone or with a frame. */
    assert(!iomfb_m4_set_ctm(&owner,&warm,true,&at) && at==KTIME_MIN);
    assert(!iomfb_m4_set_ctm(&owner,&warm,false,NULL));
    assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
    expect("S");
    assert(matrix_calls==1);

    /* A commit without a frame: the matrix, then the frame on screen again. */
    unsigned refs=fb.refs;
    warmer.matrix[8]=0x40000000ULL;
    assert(!iomfb_m4_set_ctm(&owner,&warmer,true,&at));
    expect("MS");
    assert(matrix_calls==2 && coefficient(8)==0x40000000ULL && fb.refs==refs && dcp.active_fb==&fb);
    assert(at==d590_at(publications)); /* that swap's D590 */

    /* Back to none: the identity goes out. */
    assert(!iomfb_m4_set_ctm(&owner,NULL,true,NULL));
    expect("MS");
    for(int i=0;i<9;i++)
        assert(coefficient(i)==(i%4==0 ? 1ULL<<32 : 0));

    /* Blanked: kept until the frame that powers the display up, then sent first. */
    assert(!iomfb_m4_blank(&owner));
    expect("S");
    at=KTIME_MIN;
    assert(!iomfb_m4_set_ctm(&owner,&warm,true,&at) && at==KTIME_MIN);
    assert(!events[0] && dcp.ctm_pending);
    assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
    expect("PMS");

    /* Refused: the frame is still shown, and only a new matrix is sent again. */
    matrix_status=2;
    assert(!iomfb_m4_set_ctm(&owner,&warmer,true,NULL));
    expect("MS");
    assert(!dcp.error && !dcp.ctm_pending);
    matrix_status=0;
    assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
    expect("S");
    assert(!iomfb_m4_set_ctm(&owner,&warm,true,NULL));
    expect("MS");
    assert(matrix_calls==6);

    /* With an adaptation (True Tone) too: one matrix, the adaptation after the CRTC's. */
    dcp.adapt[0]=dcp.adapt[4]=1LL<<31; dcp.adapt_active=true; dcp.adapt_pending=true;
    assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
    expect("MS");
    assert(matrix_calls==7 && !dcp.adapt_pending && !dcp.ctm_pending);
    assert(coefficient(0)==0x80000000ULL && coefficient(4)==0x60000000ULL);
    assert(coefficient(6)==0xfffffffff0000000ULL && coefficient(8)==0x80000000ULL);
    /* The CRTC's matrix back to none: the adaptation alone. */
    assert(!iomfb_m4_set_ctm(&owner,NULL,true,NULL));
    expect("MS");
    assert(matrix_calls==8 && coefficient(0)==0x80000000ULL && coefficient(4)==0x80000000ULL);
    assert(coefficient(6)==0 && coefficient(8)==1ULL<<32);

    /* A swap that completes without its D590 time kept: now, never an earlier swap's. */
    forget_d590=true;
    assert(!iomfb_m4_present_at(&owner,&fb,0x10000100000ULL,0x2000000,0,&at));
    expect("S");
    assert(at==clock_ns && at!=d590_at(publications-1));
    forget_d590=false;

    /* A swap that times out after its D590 came in: the frame is not shown, no time. */
    {
        struct apple_dcp o4={0};
        struct iomfb_m4 d4={.owner=&o4};
        struct dcp_m4_runtime r4={.dcp=&d4};
        o4.v26_6=&d4; d4.runtime=&r4;
        assert(!dcp_bl_init(&o4.backlight.state,500,true,120,false,0));
        order=0; failure=1; at=KTIME_MIN;
        assert(iomfb_m4_present_at(&o4,&fb,0x10000100000ULL,0x2000000,0,&at)==-ETIMEDOUT);
        expect("S");
        assert(at==KTIME_MIN && r4.swap_done_ts==d590_at(publications) && d4.error==-ETIMEDOUT);
        order=1; failure=0;
    }

    /* A failed transport fails the session: no swap follows, the frame on screen stays. */
    {
        struct drm_framebuffer next=fb;
        struct apple_dcp o2={0};
        struct iomfb_m4 d2={.owner=&o2};
        struct dcp_m4_runtime r2={.dcp=&d2};
        o2.v26_6=&d2; d2.runtime=&r2; next.refs=1;
        assert(!dcp_bl_init(&o2.backlight.state,500,true,120,false,0));
        assert(!iomfb_m4_present(&o2,&fb,0x10000100000ULL,0x2000000));
        expect("S");
        refs=fb.refs;
        matrix_error=-ETIMEDOUT;
        assert(!iomfb_m4_set_ctm(&o2,&warm,false,NULL));
        at=KTIME_MIN;
        assert(iomfb_m4_present_at(&o2,&next,0x10000300000ULL,0x2000000,0,&at)==-ETIMEDOUT);
        assert(at==KTIME_MIN);
        expect("M");
        assert(d2.error==-ETIMEDOUT && d2.active_fb==&fb && fb.refs==refs && next.refs==1);
        matrix_error=0;
    }

    /* An external DCP has no matrix. */
    {
        struct apple_dcp o3={0};
        struct iomfb_m4 d3={.owner=&o3,.external=true};
        struct dcp_m4_runtime r3={.dcp=&d3};
        o3.v26_6=&d3; d3.runtime=&r3;
        assert(!iomfb_m4_has_ctm(&o3));
        assert(!iomfb_m4_set_ctm(&o3,&warm,true,NULL) && !events[0] && !d3.ctm_set);
    }
    /* Shown frames restart the idle-cache countdown; nothing here powers down. */
    assert(cache_kicks && !scheduled && !ungates);
    (void)cancelled; (void)ons_at_ungate; (void)deferred_kicks; (void)power_offs;
    assert(!adapt_queued); /* the CRTC's matrix never queues the adaptation work */
    (void)carried_nits; (void)carried_brightness;
    puts("PASS no set_matrix until a matrix is asked for, and none for an unchanged one");
    puts("PASS set_matrix (location 9, two's complement Q32.32) goes before the swap that shows it");
    puts("PASS a frameless commit presents the frame on screen again; blanked, the power-up frame carries it");
    puts("PASS a refused matrix leaves frames going; a failed transport fails the session before any swap");
    puts("PASS with an adaptation (True Tone) the panel gets one matrix, the adaptation after the CRTC's");
    puts("PASS an external DCP offers no matrix");
    puts("PASS a swap hands back its own D590 time; a commit that sends none, or fails, hands back none");
    puts("PASS a swap whose D590 time was not kept hands back the current time, never an earlier swap's");
    puts("PASS a swap that times out after its D590 hands back no time");
    return 0;
}
'''


def adaptation(root):
    """The panel_adaptation sysfs path, wire format, clamping, and power-gate safety."""
    return backend(root) + r'''
static u64 req_word(unsigned i)
{
    u64 v;
    memcpy(&v, matrix_request + 4 + i * 8, sizeof(v));
    return v;
}

int main(void)
{
    struct drm_format_info fmt={.format=DRM_FORMAT_XRGB8888,.num_planes=1};
    struct drm_framebuffer fb={.format=&fmt,.width=2560,.height=1664,.pitches={10240},.refs=1};
    struct apple_dcp owner={0};
    struct device dev={.drvdata=&owner};
    struct device_attribute attr={0};
    struct iomfb_m4 dcp={.owner=&owner,.dev=&dev};
    struct dcp_m4_runtime runtime={.dcp=&dcp};
    const char *id_str="4294967296 0 0 0 4294967296 0 0 0 4294967296\n";
    const char *warm_str="4294967296 0 0 0 3650722201 0 0 0 2800000000\n";
    char buf[256];
    ssize_t n;

    owner.v26_6=&dcp; dcp.runtime=&runtime;
    for(unsigned i=0;i<9;i++) dcp.adapt[i]=(i%4==0)?(1LL<<32):0;
    assert(!dcp_bl_init(&owner.backlight.state,500,true,120,false,0));

    /* Show returns identity at boot; writing identity sends nothing. */
    n=panel_adaptation_show(&dev,&attr,buf);
    assert(n==(ssize_t)strlen(id_str) && !strcmp(buf,id_str));
    assert(panel_adaptation_store(&dev,&attr,id_str,strlen(id_str))==(ssize_t)strlen(id_str));
    assert(!dcp.adapt_active && !dcp.adapt_pending && !adapt_queued && !matrix_calls);

    /* Malformed inputs are rejected without touching stored state. */
    assert(panel_adaptation_store(&dev,&attr,"",0)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"1 2 3\n",6)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"1-2 0 0 4294967296 0 0 0 4294967296\n",36)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"1+2 0 0 4294967296 0 0 0 4294967296\n",36)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"4294967296 0 0 0 4294967296 0 0 0 1-2\n",38)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"0x10 0 0 0 4294967296 0 0 0 4294967296\n",39)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"- 0 0 0 4294967296 0 0 0 4294967296\n",36)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"9223372036854775808 0 0 0 4294967296 0 0 0 4294967296\n",54)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"-9223372036854775809 0 0 0 4294967296 0 0 0 4294967296\n",55)==-EINVAL);
    assert(panel_adaptation_store(&dev,&attr,"4294967296 0 0 0 4294967296 0 0 0 4294967296 extra\n",51)==-EINVAL);
    static const char nul_trail[]="4294967296 0 0 0 4294967296 0 0 0 4294967296\0junk";
    assert(panel_adaptation_store(&dev,&attr,nul_trail,sizeof(nul_trail)-1)==-EINVAL);
    static const char nul_end[]="4294967296 0 0 0 4294967296 0 0 0 4294967296\0";
    assert(panel_adaptation_store(&dev,&attr,nul_end,sizeof(nul_end)-1)==-EINVAL);
    assert(!dcp.adapt_active && !dcp.adapt_pending && !adapt_queued && !matrix_calls);

    /* Valid whitespace variations (no trailing newline, leading/tab spaces) work. */
    const char *id_ws="  4294967296\t0 0 0 4294967296 0 0 0 4294967296 ";
    assert(panel_adaptation_store(&dev,&attr,id_ws,strlen(id_ws))==(ssize_t)strlen(id_ws));
    assert(!dcp.adapt_active && !dcp.adapt_pending && !adapt_queued && !matrix_calls);

    /* Out-of-range S64 boundary coefficients are clamped to [-4.0, +4.0]. */
    const char *huge="9223372036854775807 -9223372036854775808 0 0 4294967296 0 0 0 4294967296\n";
    assert(panel_adaptation_store(&dev,&attr,huge,strlen(huge))==(ssize_t)strlen(huge));
    assert(dcp.adapt[0]==(4LL<<32) && dcp.adapt[1]==-(4LL<<32));
    assert(dcp.adapt_active && dcp.adapt_pending && adapt_queued==1);
    iomfb_m4_adapt_work(&dcp.adapt_work);
    assert(matrix_calls==1 && !dcp.adapt_pending);
    assert(get_unaligned_le32(matrix_request)==9 && matrix_request[76]==0);
    assert(req_word(0)==(u64)(4LL<<32) && req_word(1)==(u64)(-(4LL<<32)));

    /* Warm matrix sends A423 once; identical rewrite sends nothing. */
    assert(panel_adaptation_store(&dev,&attr,warm_str,strlen(warm_str))==(ssize_t)strlen(warm_str));
    assert(adapt_queued==2 && dcp.adapt_pending);
    iomfb_m4_adapt_work(&dcp.adapt_work);
    assert(matrix_calls==2 && !dcp.adapt_pending);
    assert(req_word(4)==3650722201ULL && req_word(8)==2800000000ULL);
    assert(panel_adaptation_store(&dev,&attr,warm_str,strlen(warm_str))==(ssize_t)strlen(warm_str));
    assert(adapt_queued==2 && !dcp.adapt_pending && matrix_calls==2);

    /* Blanked / gated / powered_off writes never send A423; wake applies P->M->S. */
    assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
    assert(!iomfb_m4_blank(&owner));
    assert(dcp.display_off && dcp.adapt_pending);
    dcp.gated=true;
    unsigned q_before=adapt_queued, m_before=matrix_calls;
    const char *warm2="4294967296 0 0 0 3500000000 0 0 0 2600000000\n";
    assert(panel_adaptation_store(&dev,&attr,warm2,strlen(warm2))==(ssize_t)strlen(warm2));
    assert(adapt_queued==q_before && matrix_calls==m_before && dcp.adapt_pending);
    iomfb_m4_adapt_work(&dcp.adapt_work);
    assert(matrix_calls==m_before && dcp.adapt_pending && !dcp.error);
    events[0]=0;
    assert(!iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000));
    assert(!strcmp(events,"PMS") && matrix_calls==m_before+1 && !dcp.adapt_pending);
    assert(req_word(4)==3500000000ULL && req_word(8)==2600000000ULL);

    /* Firmware status refusal warns without failing the session. */
    matrix_status=7;
    assert(panel_adaptation_store(&dev,&attr,warm_str,strlen(warm_str))==(ssize_t)strlen(warm_str));
    iomfb_m4_adapt_work(&dcp.adapt_work);
    assert(!dcp.error && !dcp.adapt_pending);
    matrix_status=0;

    /* Identity clears an active adaptation once, then subsequent writes do nothing. */
    assert(panel_adaptation_store(&dev,&attr,id_str,strlen(id_str))==(ssize_t)strlen(id_str));
    assert(!dcp.adapt_active && dcp.adapt_pending);
    iomfb_m4_adapt_work(&dcp.adapt_work);
    assert(!dcp.adapt_pending && req_word(0)==(1ULL<<32) && req_word(4)==(1ULL<<32) && req_word(8)==(1ULL<<32));
    m_before=matrix_calls;
    assert(panel_adaptation_store(&dev,&attr,id_str,strlen(id_str))==(ssize_t)strlen(id_str));
    assert(!dcp.adapt_pending && matrix_calls==m_before);

    /* External DCP refuses panel_adaptation show/store with -ENODEV. */
    dcp.external=true;
    assert(panel_adaptation_show(&dev,&attr,buf)==-ENODEV);
    assert(panel_adaptation_store(&dev,&attr,warm_str,strlen(warm_str))==-ENODEV);
    dcp.external=false;

    /* Transport failure during present fails the session before swap. */
    assert(panel_adaptation_store(&dev,&attr,warm_str,strlen(warm_str))==(ssize_t)strlen(warm_str));
    matrix_error=-ETIMEDOUT; events[0]=0;
    assert(iomfb_m4_present(&owner,&fb,0x10000100000ULL,0x2000000)==-ETIMEDOUT);
    assert(!strcmp(events,"M") && dcp.error==-ETIMEDOUT);
    matrix_error=0;

    assert(ungates==1 && power_offs==1 && power_ons==1 && !scheduled);
    (void)cancelled; (void)ons_at_ungate; (void)deferred_kicks;
    (void)cache_kicks; (void)carried_nits; (void)carried_brightness;

    puts("PASS panel_adaptation format, clamping, idle no-op, gated deferral, P->M->S wake, and error handling");
    return 0;
}
'''


def backlight_defer(root):
    """M4 brightness-only swaps defer while frames flow and still run on a static display."""
    return backend(root) + r'''
static void run_bl_work(struct iomfb_m4 *dcp)
{
    /* The workqueue clears PENDING before running the callback. */
    dcp->backlight_work.pending = false;
    iomfb_m4_backlight_work(&dcp->backlight_work.work);
}

int main(void)
{
    struct drm_format_info fmt = {.format = DRM_FORMAT_XRGB8888, .num_planes = 1};
    struct drm_framebuffer fb = {.format = &fmt, .width = 2560, .height = 1664,
                                 .pitches = {10240}, .refs = 1};
    struct apple_dcp owner = {0};
    struct iomfb_m4 dcp = {.owner = &owner};
    struct dcp_m4_runtime runtime = {.dcp = &dcp, .wq = (void *)2};
    struct drm_color_ctm warm = {{1ULL << 32, 0, 0, 0, 0xc0000000ULL, 0, 0, 0, 0x80000000ULL}};

    order = 1;
    owner.v26_6 = &dcp;
    dcp.runtime = &runtime;
    assert(!dcp_bl_init(&owner.backlight.state, 500, true, 120, false, 0));

    /* Pre-first-flip startup surface (last_flip == 0): kick waits, then work swaps. */
    clock_ns = 100000000LL; /* 100 ms */
    assert(!dcp_m4_direct_frame(&dcp.active_frame, 0x10000100000ULL, 0x2000000,
                                2560, 1664, 10240, false));
    assert(!dcp_bl_request(&owner.backlight.state, 200, false, false));
    iomfb_m4_backlight_kick(&owner);
    assert(dcp.backlight_work.pending && dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS);
    assert(dcp.backlight_work.queues == 1);
    /* Repeated kicks while pending do not push back the deadline (no static starvation). */
    assert(!dcp_bl_request(&owner.backlight.state, 220, false, false));
    iomfb_m4_backlight_kick(&owner);
    assert(dcp.backlight_work.pending && dcp.backlight_work.queues == 1);
    assert(!dcp.backlight_work.mods && dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS);
    clock_ns += DCP_M4_BL_FLIP_WAIT_MS * 1000000LL;
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 1 && owner.backlight.state.actual == 220);
    assert(carried_brightness && carried_nits == 220 && !dcp.backlight_work.pending);
    assert(!dcp.last_flip); /* brightness-only swap never updates last_flip */

    /* Active 60 Hz flips carry pending brightness: zero brightness-only swaps. */
    clock_ns = 200000000LL; /* 200 ms */
    assert(!iomfb_m4_present(&owner, &fb, 0x10000100000ULL, 0x2000000));
    assert(dcp.last_flip == clock_ns);
    assert(!dcp_bl_request(&owner.backlight.state, 300, false, false));
    iomfb_m4_backlight_kick(&owner);
    assert(dcp.backlight_work.pending && dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS);
    clock_ns += 16000000LL; /* +16 ms: next 60 Hz frame carries 300 nits */
    assert(!iomfb_m4_present(&owner, &fb, 0x10000100000ULL, 0x2000000));
    assert(carried_brightness && carried_nits == 300 && owner.backlight.state.actual == 300);
    assert(dcp.brightness_swaps == 1);
    /* The stale delayed wakeup sees nothing pending and does nothing. */
    clock_ns += 9000000LL;
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 1 && !dcp.backlight_work.pending);

    /* Work firing too soon after a recent flip re-arms for the remaining wait. */
    clock_ns = dcp.last_flip + 13000000LL; /* 13 ms since last_flip */
    assert(!dcp_bl_request(&owner.backlight.state, 350, false, false));
    iomfb_m4_backlight_kick(&owner);
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 1 && owner.backlight.state.actual == 300);
    assert(dcp.backlight_work.pending);
    assert(dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS - 13);
    /* Next frame arrives 4 ms later and carries 350 nits before the re-armed timer. */
    clock_ns += 4000000LL;
    assert(!iomfb_m4_present(&owner, &fb, 0x10000100000ULL, 0x2000000));
    assert(carried_brightness && carried_nits == 350 && owner.backlight.state.actual == 350);
    assert(dcp.brightness_swaps == 1);

    /* Sub-millisecond boundary (24.9 ms since last_flip): re-arms for 1 ms, never 0. */
    assert(!dcp_bl_request(&owner.backlight.state, 380, false, false));
    clock_ns = dcp.last_flip + (DCP_M4_BL_FLIP_WAIT_MS - 1) * 1000000LL + 900000LL;
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 1 && owner.backlight.state.actual == 350);
    assert(dcp.backlight_work.pending && dcp.backlight_work.delay == 1);
    /* Static fallback once DCP_M4_BL_FLIP_WAIT_MS has elapsed since last_flip. */
    clock_ns += 1000000LL;
    unsigned kicks_before = cache_kicks;
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 2 && owner.backlight.state.actual == 380);
    assert(!dcp.backlight_work.pending && cache_kicks == kicks_before + 1);
    /* A second brightness write on the static screen is not deferred by the first swap. */
    assert(!dcp_bl_request(&owner.backlight.state, 400, false, false));
    iomfb_m4_backlight_kick(&owner);
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 3 && owner.backlight.state.actual == 400);
    assert(!dcp.backlight_work.pending);

    /* CRTC-only CTM swap also records last_flip so a following brightness write defers. */
    clock_ns += 50000000LL;
    assert(!iomfb_m4_set_ctm(&owner, &warm, true, NULL));
    assert(dcp.last_flip == clock_ns);
    assert(!dcp_bl_request(&owner.backlight.state, 410, false, false));
    clock_ns += 10000000LL; /* 10 ms after CTM swap */
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 3 && dcp.backlight_work.pending);
    assert(dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS - 10);

    /* Blank cancels pending backlight work and blocks swaps while off/gated/quiescing. */
    assert(!iomfb_m4_blank(&owner));
    assert(!dcp.backlight_work.pending && dcp.display_off && !dcp.active_frame.dva);
    assert(!dcp_bl_request(&owner.backlight.state, 420, false, false));
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 3 && !dcp.backlight_work.pending);

    /* Guard against powered_off, gated and quiescing even if active_frame were set. */
    assert(!iomfb_m4_present(&owner, &fb, 0x10000100000ULL, 0x2000000));
    clock_ns += 50000000LL;
    assert(!dcp_bl_request(&owner.backlight.state, 430, false, false));
    dcp.powered_off = true;
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 3 && !dcp.backlight_work.pending);
    dcp.powered_off = false;
    dcp.gated = true;
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 3 && !dcp.backlight_work.pending);
    dcp.gated = false;
    owner.quiescing = true;
    unsigned q_before = dcp.backlight_work.queues;
    iomfb_m4_backlight_kick(&owner);
    assert(dcp.backlight_work.queues == q_before && !dcp.backlight_work.pending);
    run_bl_work(&dcp);
    assert(dcp.brightness_swaps == 3 && !dcp.backlight_work.pending);

    (void)scheduled; (void)cancelled; (void)ungates; (void)ons_at_ungate;
    (void)power_offs; (void)power_ons; (void)matrix_calls; (void)adapt_queued;
    (void)deferred_kicks;
    /* A completed zero is a real level. Ordinary flips must not relight it. */
    owner.quiescing = false;
    owner.output_edr = true;
    owner.panel.peak_nits = 1600;
    owner.panel.edr_ceiling = 16000;
    owner.edr_hm = 4000;
    owner.edr_bl_off = false;
    owner.edr_ramping = true;
    assert(!dcp_bl_init(&owner.backlight.state, 500, true, 120, false, 0));
    assert(!dcp_bl_request(&owner.backlight.state, 0, false, false));
    mutex_lock(&dcp.lock);
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(carried_brightness && !carried_nits && !owner.edr_ramping);
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(!carried_brightness && !owner.backlight.state.actual);

    /* A dark flip after power loss leaves restart for the first lit swap. */
    owner.edr_restart = true;
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(owner.edr_restart && !owner.edr_ramping);
    assert(!dcp_bl_request(&owner.backlight.state, 120, false, false));
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(!owner.edr_restart && owner.edr_ramping);
    assert(owner.edr_hm == DCP_EDR_STEP_UP + 1 && carried_nits == 125);

    /* Clear swap winds raised EDR down to 1.0 without setting BL_UPDATE. */
    owner.edr_hm = 4000;
    owner.edr_sent = true;
    owner.edr_restart = true;
    assert(!iomfb_m4_swap(&dcp, NULL));
    assert(!carried_brightness && carried_edr_scale_flag && carried_edr_headroom_flag);
    assert(carried_edr_scale == 0x3ff0000000000000ULL);
    assert(carried_edr_headroom == 0x3ff0000000000000ULL);
    assert(owner.edr_restart && !owner.edr_hm && !owner.edr_sent && !owner.edr_ramping);

    /* Power-off holds EDR at 1.0 until D594(enabled=1) clears edr_bl_off and resends. */
    owner.edr_restart = true;
    owner.edr_bl_off = true;
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(carried_brightness && carried_nits == 120);
    assert(carried_edr_scale == 0x3ff0000000000000ULL);
    assert(carried_edr_headroom == 0x3ff0000000000000ULL);
    assert(owner.edr_restart && !owner.edr_ramping && owner.edr_hm == DCP_EDR_UNITY);
    assert(!dcp_m4_runtime_backlight_enable(&runtime, false));
    assert(owner.edr_bl_off);
    /*
     * Even when dcp_backlight_dpms(true) pre-queued backlight_work earlier during
     * resume (leaving e.g. 7 ms remaining), D594 must push the deadline back out to
     * the full DCP_M4_BL_FLIP_WAIT_MS via mod_delayed_work().
     */
    dcp.backlight_work.pending = true;
    dcp.backlight_work.delay = 7;
    unsigned m_before = dcp.backlight_work.mods;
    assert(!dcp_m4_runtime_backlight_enable(&runtime, true));
    assert(!owner.edr_bl_off && !dcp.bl_enable_resend);
    assert(dcp_backlight_pending(&owner) && dcp.backlight_work.mods == m_before + 1);
    assert(dcp.backlight_work.pending && dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS);
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(!owner.edr_restart && owner.edr_ramping);
    assert(owner.edr_hm == DCP_EDR_STEP_UP + 1 && carried_nits == 125);

    /* D594 arriving while Swap #1 backlight is in flight latches and defers on completion. */
    jiffies += 2 * HZ;
    owner.edr_restart = true;
    owner.edr_bl_off = true;
    dcp.backlight_work.pending = true;
    dcp.backlight_work.delay = 5;
    assert(!dcp_bl_request(&owner.backlight.state, 140, false, false));
    m_before = dcp.backlight_work.mods;
    inject_d594_in_swap = true;
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(!owner.edr_bl_off && !dcp.bl_enable_resend);
    assert(dcp_backlight_pending(&owner) && dcp.backlight_work.mods == m_before + 1);
    assert(dcp.backlight_work.pending && dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS);
    assert(owner.edr_restart && !owner.edr_ramping && carried_nits == 140);

    /*
     * Complete the resend, then verify repeated D594 notifications within the
     * same cycle are rate limited without latching bl_enable_resend, while a
     * second power cycle inside the resend interval (+500 ms and +1000 ms) gets
     * one fresh resend opportunity.
     */
    owner.output_edr = false;
    owner.edr_hm = 0;
    owner.edr_sent = false;
    owner.edr_ramping = false;
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(!dcp_backlight_pending(&owner) && !owner.backlight.state.in_flight);

    /* Same-cycle repeat inside HZ: rate limited, zero kicks, no stale latch. */
    jiffies += HZ / 2;
    dcp.backlight_work.pending = false;
    m_before = dcp.backlight_work.mods;
    assert(!dcp_m4_runtime_backlight_enable(&runtime, true));
    assert(!dcp_backlight_pending(&owner) && !dcp.bl_enable_resend);
    assert(dcp.backlight_work.mods == m_before);

    /* Second power cycle at +500 ms from Cycle 1 resend: fresh resend fires. */
    assert(!dcp_m4_set_power_state(&dcp, false));
    assert(owner.edr_bl_off && !dcp.bl_enable_resend);
    assert(!dcp_m4_set_power_state(&dcp, true));
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(!dcp_backlight_pending(&owner) && !owner.backlight.state.in_flight);
    dcp.backlight_work.pending = false;
    m_before = dcp.backlight_work.mods;
    assert(!dcp_m4_runtime_backlight_enable(&runtime, true));
    assert(!owner.edr_bl_off && !dcp.bl_enable_resend);
    assert(dcp_backlight_pending(&owner) && dcp.backlight_work.mods == m_before + 1);
    assert(dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS);
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(!dcp_backlight_pending(&owner));

    /* Same-cycle repeat at exact +HZ boundary stays rate limited without latching. */
    jiffies += HZ;
    dcp.backlight_work.pending = false;
    m_before = dcp.backlight_work.mods;
    assert(!dcp_m4_runtime_backlight_enable(&runtime, true));
    assert(!dcp_backlight_pending(&owner) && !dcp.bl_enable_resend);
    assert(dcp.backlight_work.mods == m_before);

    /* Third power cycle at exact +HZ boundary still gets its own resend. */
    assert(!dcp_m4_set_power_state(&dcp, false));
    assert(!dcp_m4_set_power_state(&dcp, true));
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    dcp.backlight_work.pending = false;
    m_before = dcp.backlight_work.mods;
    assert(!dcp_m4_runtime_backlight_enable(&runtime, true));
    assert(!owner.edr_bl_off && !dcp.bl_enable_resend);
    assert(dcp_backlight_pending(&owner) && dcp.backlight_work.mods == m_before + 1);
    assert(dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS);
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));

    /* In-flight D594 on a rapid second power cycle (no +2s jump) still latches and defers. */
    assert(!dcp_m4_set_power_state(&dcp, false));
    assert(!dcp_m4_set_power_state(&dcp, true));
    dcp.backlight_work.pending = true;
    dcp.backlight_work.delay = 3;
    assert(!dcp_bl_request(&owner.backlight.state, 160, false, false));
    m_before = dcp.backlight_work.mods;
    inject_d594_in_swap = true;
    assert(!iomfb_m4_swap(&dcp, &dcp.active_frame));
    assert(!owner.edr_bl_off && !dcp.bl_enable_resend);
    assert(dcp_backlight_pending(&owner) && dcp.backlight_work.mods == m_before + 1);
    assert(dcp.backlight_work.delay == DCP_M4_BL_FLIP_WAIT_MS);
    assert(carried_nits == 160);

    /* Deferred kick obeys quiescing guard. */
    owner.quiescing = true;
    dcp.backlight_work.pending = false;
    m_before = dcp.backlight_work.mods;
    iomfb_m4_backlight_kick_defer(&owner);
    assert(dcp.backlight_work.mods == m_before && !dcp.backlight_work.pending);
    owner.quiescing = false;
    mutex_unlock(&dcp.lock);
    puts("PASS M4 brightness-only swaps defer while frames flow and fall back on a static display");
    return 0;
}
'''


# macOS's preferred internal-panel timings (ID 2), horizontal then vertical, in
# the profile's field order. The J604's also come from its fixture report.
TIMING_FIELDS = ('Active', 'Total', 'FrontPorch', 'SyncWidth', 'BackPorch',
                 'PreciseSyncRate', 'SyncPolarity', 'PixelRepetition')
PANEL_TIMINGS = {
    'j713': ((2560, 2640, 8, 32, 40, 6877358, 1, 0), (1664, 1749, 33, 8, 44, 3932166, 1, 0)),
    'j715': ((2880, 2960, 8, 32, 40, 7710975, 1, 0), (1864, 1961, 47, 8, 42, 3932165, 1, 0)),
    'j604': ((3024, 3104, 8, 32, 40, 16986999, 1, 0), (1964, 2160, 102, 8, 86, 7864351, 1, 0)),
}
# hdisplay, hsync_start, hsync_end, htotal, vdisplay, vsync_start, vsync_end,
# vtotal, clock_khz, refresh_16_16
PANEL_MODES = {
    'j713': (2560, 2568, 2600, 2640, 1664, 1697, 1705, 1749, 277042, 3932166),
    'j715': (2880, 2888, 2920, 2960, 1864, 1911, 1919, 1961, 348274, 3932165),
    'j604': (3024, 3032, 3064, 3104, 1964, 2066, 2074, 2160, 804560, 7864351),
}

TIMING_SHIMS = r'''
#include <stdlib.h>
#define GFP_KERNEL 0
static void *kzalloc(size_t size, int flags) { (void)flags; return calloc(1, size); }
static void kfree(void *p) { free(p); }
static inline u64 get_unaligned_le64(const void *p) {
    const u8 *b = p; u64 v = 0;
    for (unsigned i = 0; i < 8; i++) v |= (u64)b[i] << (8 * i);
    return v;
}
'''

TIMING_MAIN = r'''
struct timing_case {
    const char *name;
    const struct dcp_m4_panel *panel;
    const u8 *data;
    size_t size;
    int expect;
    u32 mode[10];
};
static const struct timing_case cases[] = {
%s
};
int main(void)
{
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        const struct timing_case *c = &cases[i];
        struct dcp_m4_timing t;
        int ret;
        memset(&t, 0xa5, sizeof(t));
        dcp_m4_panel = c->panel;
        ret = dcp_m4_parse_timing(c->data, c->size, &t);
        if (ret != c->expect) {
            printf("FAIL %%s: %%d, expected %%d\n", c->name, ret, c->expect);
            return 1;
        }
        if (!ret) {
            const u32 got[10] = {t.hdisplay, t.hsync_start, t.hsync_end, t.htotal,
                t.vdisplay, t.vsync_start, t.vsync_end, t.vtotal, t.clock_khz, t.refresh_16_16};
            if (t.id != 2 || t.color_id != 1 || memcmp(got, c->mode, sizeof(got))) {
                printf("FAIL %%s: wrong mode\n", c->name);
                return 1;
            }
        }
        printf("PASS %%s: %%s\n", c->name, ret ? "refused" : "adopted");
    }
    return 0;
}
'''


def no_swap_seq(root):
    """A commit that sends no swap completes with the flip sequence as it stands."""
    dcp = (root / APPLE / 'dcp.c').read_text()
    functions = '\n'.join(block(dcp, name) for name in (
        'static void send_vblank_event(',
        'static u64 dcp_crtc_next_flip_seq(',
        'static u64 dcp_crtc_flip_seq_at(',
        'static void dcp_crtc_send_page_flip_event(',
        'void dcp_drm_crtc_page_flip(',
        'void dcp_drm_crtc_no_swap(',
    ))
    return r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <limits.h>
#include <stddef.h>
typedef uint64_t u64;
typedef int64_t s64;
typedef s64 ktime_t;
#define KTIME_MIN INT64_MIN
#define NSEC_PER_SEC 1000000000LL
#define NSEC_PER_USEC 1000LL
#define DRM_EVENT_VBLANK 0x01
#define DRM_EVENT_FLIP_COMPLETE 0x02
#define max_t(type, a, b) ((type)(a) > (type)(b) ? (type)(a) : (type)(b))
#define ktime_sub(a, b) ((a) - (b))
#define ktime_to_ns(t) (t)
#define ktime_sub_us(t, us) ((t) - (s64)(us) * NSEC_PER_USEC)
#define ktime_us_delta(a, b) (((a) - (b)) / NSEC_PER_USEC)
static u64 div_u64(u64 n, unsigned d) { return n / d; }
static u64 div64_u64(u64 n, u64 d) { return n / d; }
struct timespec64 { s64 tv_sec; long tv_nsec; };
static struct timespec64 ktime_to_timespec64(ktime_t t)
{
    return (struct timespec64){t / NSEC_PER_SEC, t % NSEC_PER_SEC};
}
struct drm_display_mode { int hz; };
static int drm_mode_vrefresh(const struct drm_display_mode *m) { return m->hz; }
struct drm_device { int event_lock; };
struct drm_crtc { struct drm_device *dev; struct drm_display_mode mode; };
struct drm_pending_event { int sent; ktime_t at; };
struct drm_event { unsigned type; };
struct drm_event_vblank {
    struct drm_event base; unsigned tv_sec, tv_usec, sequence;
};
struct drm_pending_vblank_event {
    struct drm_pending_event base; unsigned pipe;
    union { struct drm_event base; struct drm_event_vblank vbl; } event;
};
struct apple_crtc {
    struct drm_crtc base; struct drm_pending_vblank_event *event;
    u64 flip_seq; ktime_t flip_seq_time;
};
struct apple_dcp { struct apple_crtc *crtc; ktime_t swap_start; };
#define spin_lock_irqsave(p, flags) do { (flags) = 0; assert(!*(p)); *(p) = 1; } while (0)
#define spin_unlock_irqrestore(p, flags) do { (void)(flags); assert(*(p)); *(p) = 0; } while (0)
static unsigned drm_crtc_index(struct drm_crtc *c) { (void)c; return 1; }
static void drm_send_event_timestamp_locked(struct drm_device *dev,
                                            struct drm_pending_event *e, ktime_t at)
{
    assert(dev->event_lock);
    assert(!e->sent++);
    e->at = at;
}
static unsigned vblank_events;
static void drm_crtc_send_vblank_event(struct drm_crtc *c, struct drm_pending_vblank_event *e)
{
    assert(c->dev->event_lock);
    assert(!e->base.sent++);
    vblank_events++;
}
''' + functions + r'''

#define MS(x) ((ktime_t)((x) * 1000000.0))
static struct drm_device dev;
static struct apple_crtc crtc = {.base = {.dev = &dev, .mode = {.hz = 60}}};
static struct apple_dcp dcp = {.crtc = &crtc, .swap_start = KTIME_MIN};

static unsigned flip(ktime_t at)
{
    struct drm_pending_vblank_event e = {.event.base.type = DRM_EVENT_FLIP_COMPLETE};
    crtc.event = &e;
    dcp_drm_crtc_page_flip(&dcp, at);
    assert(!crtc.event && e.base.sent == 1 && e.base.at == at && e.pipe == 1);
    return e.event.vbl.sequence;
}

static unsigned no_swap(ktime_t at)
{
    struct drm_pending_vblank_event e = {.event.base.type = DRM_EVENT_FLIP_COMPLETE};
    u64 seq = crtc.flip_seq;
    ktime_t clock = crtc.flip_seq_time;
    crtc.event = &e;
    dcp_drm_crtc_no_swap(&dcp, at);
    assert(!crtc.event && e.base.sent == 1 && e.base.at == at && e.pipe == 1 && !dev.event_lock);
    assert(e.event.vbl.tv_sec == at / NSEC_PER_SEC);
    /* The flip clock belongs to the swaps. */
    assert(crtc.flip_seq == seq && crtc.flip_seq_time == clock);
    return e.event.vbl.sequence;
}

int main(void)
{
    const double f = 1000.0 / 60;
    ktime_t t0 = MS(1000);

    /* Before the first flip there is nothing to count from. */
    assert(no_swap(MS(500)) == 0);
    assert(flip(t0) == 1);
    /* Mid-refresh: the sequence stays, it does not drop to 0. */
    assert(no_swap(t0 + MS(5)) == 1);
    assert(no_swap(t0 + MS(16)) == 1);
    /* The next flip one refresh later is still one step on, not two. */
    assert(flip(t0 + MS(f)) == 2);
    /* Whole refreshes since the last flip count; the next flip goes past them. */
    assert(no_swap(t0 + MS(f) + MS(2.5 * f)) == 4);
    assert(flip(t0 + MS(f) + MS(3 * f)) == 5);
    /* A no-swap event right after a flip, and one stamped before it. */
    assert(no_swap(t0 + MS(4 * f)) == 5);
    assert(no_swap(t0 + MS(3.9 * f)) == 5);
    /* Long idle: an estimate that the next flip never undercuts. */
    {
        unsigned idle = no_swap(t0 + MS(4 * f) + MS(10000));
        assert(idle == 5 + 600 - 1 || idle == 5 + 600);
        assert(flip(t0 + MS(4 * f) + MS(10000) + MS(f)) > idle);
    }
    /* No refresh rate: no estimate, the sequence still holds. */
    crtc.base.mode.hz = 0;
    assert(no_swap(t0 + MS(20000)) == crtc.flip_seq);
    crtc.base.mode.hz = 60;
    /* Other event types and no pending event go the way they did. */
    {
        struct drm_pending_vblank_event e = {.event.base.type = DRM_EVENT_VBLANK};
        crtc.event = &e;
        dcp_drm_crtc_no_swap(&dcp, t0 + MS(20001));
        assert(!crtc.event && vblank_events == 1 && e.base.sent == 1);
        dcp_drm_crtc_no_swap(&dcp, t0 + MS(20002));
        assert(vblank_events == 1 && !dev.event_lock);
    }
    return 0;
}
'''


def serialize(elements):
    """The DCP's binary dictionary encoding of a TimingElements array."""
    out = bytearray(struct.pack('<I', 0xd3))

    def put(kind, count, payload=b''):
        out.extend(bytes(-len(out) % 4))
        out.extend(struct.pack('<I', kind << 24 | count) + payload)

    def emit(value):
        if isinstance(value, bool):
            put(11, int(value))
        elif isinstance(value, int):
            put(4, 64, struct.pack('<Q', value))
        elif isinstance(value, str):
            put(9, len(value), value.encode())
        elif isinstance(value, bytes):
            put(10, len(value), value)
        elif isinstance(value, list):
            put(2, len(value))
            for item in value:
                emit(item)
        else:
            put(1, len(value))
            for key, item in value.items():
                emit(key)
                emit(item)

    emit(elements)
    return bytes(out)


def timing_report():
    def load(value):
        if isinstance(value, dict) and list(value) == ['data']:
            return bytes.fromhex(value['data'])
        if isinstance(value, dict):
            return {k: load(v) for k, v in value.items()}
        if isinstance(value, list):
            return [load(v) for v in value]
        return value
    fixture = json.loads((HERE / 'm4-fixtures/timing-elements.json').read_text())
    return load(fixture['j604'])


def edit(elements, index, change):
    elements = copy.deepcopy(elements)
    change(elements[index])
    return elements


def setter(*path, value):
    def change(element):
        for key in path[:-1]:
            element = element[key]
        element[path[-1]] = value
    return change


def timing_cases():
    """(name, profile, report, adopted mode or None) for the panel timing parser."""
    j604 = timing_report()
    assert [e['ID'] for e in j604] == [2, 3, 4, 5, 6, 7]
    assert [e['IsPreferred'] for e in j604] == [True] + [False] * 5
    axes = ('HorizontalAttributes', 'VerticalAttributes')
    for axis, name in enumerate(axes):
        assert tuple(j604[0][name][f] for f in TIMING_FIELDS) == PANEL_TIMINGS['j604'][axis]

    def panel(board):
        element = copy.deepcopy(j604[0])
        for axis, name in enumerate(axes):
            element[name].update(zip(TIMING_FIELDS, PANEL_TIMINGS[board][axis]))
        return [element]

    cases = []

    def case(name, profile, report, mode=None):
        cases.append((name, profile, report, mode))

    def perturbed(name, profile, report):
        for axis in axes:
            for field in TIMING_FIELDS:
                case('%s %s %s changed' % (name, axis, field), profile,
                     edit(report, 0, setter(axis, field, value=report[0][axis][field] + 1)))

    j713, j715 = panel('j713'), panel('j715')
    case('J713 single element', 'j713', j713, 'j713')
    case('J715 single element', 'j715', j715, 'j715')
    case('J713 report on the J715', 'j715', j713)
    case('J715 report on the J713', 'j713', j715)
    case('J713 with a second, 60 Hz element', 'j713', j713 + [j604[1]])
    case('J713 without ID 2', 'j713', edit(j713, 0, setter('ID', value=3)))
    case('J713 element not preferred', 'j713', edit(j713, 0, setter('IsPreferred', value=False)))
    case('J713 empty report', 'j713', [])
    perturbed('J713', 'j713', j713)
    perturbed('J715', 'j715', j715)

    case('J604 six elements', 'j604', j604, 'j604')
    case('J604 six elements, ID 2 last', 'j604', j604[1:] + j604[:1], 'j604')
    case('J604 preferred element only', 'j604', j604[:1], 'j604')
    case('J604 changed non-preferred timing', 'j604',
         edit(j604, 1, setter('VerticalAttributes', 'PreciseSyncRate', value=3932161)), 'j604')
    perturbed('J604', 'j604', j604)
    for field, value in (('IsVirtual', True), ('IsInterlaced', True), ('IsSplit', True),
                         ('IsOverscanned', True), ('TimingType', 4),
                         ('MinimumVariableRefreshRate', 48 << 16),
                         ('MaximumVariableRefreshRate', 120 << 16)):
        case('J604 %s changed' % field, 'j604', edit(j604, 0, setter(field, value=value)))
    case('J604 color depth changed', 'j604',
         edit(j604, 0, setter('ColorModes', 0, 'Depth', value=10)))
    case('J604 second color mode', 'j604',
         edit(j604, 0, lambda e: e['ColorModes'].append(dict(e['ColorModes'][0], ID=2))))
    case('J604 without ID 2 (renumbered)', 'j604', edit(j604, 0, setter('ID', value=8)))
    case('J604 without ID 2 (removed)', 'j604', j604[1:])
    case('J604 with two ID 2 elements', 'j604', edit(j604, 1, setter('ID', value=2)))
    case('J604 with a second preferred element', 'j604',
         edit(j604, 1, setter('IsPreferred', value=True)))
    case('J604 element without IsPreferred', 'j604', edit(j604, 1, lambda e: e.pop('IsPreferred')))
    case('J604 element without an ID', 'j604', edit(j604, 1, lambda e: e.pop('ID')))
    case('J604 element that is not a dictionary', 'j604', j604[:1] + [7] + j604[2:])
    case('J604 seven elements', 'j604', j604 + [dict(j604[5], ID=9)])
    case('J604 report on the J713', 'j713', j604)
    case('J604 preferred element on the J713', 'j713', j604[:1])
    case('J713 report on the J604', 'j604', j713)
    case('J604 report on the J715', 'j715', j604)
    return cases


def timing(root):
    arrays, rows = [], []
    for index, (name, profile, report, mode) in enumerate(timing_cases()):
        data = serialize(report)
        arrays.append('static const u8 report_%d[] = {%s};' % (index, ','.join(map(str, data))))
        expected = ','.join(map(str, PANEL_MODES[mode])) if mode else '0'
        rows.append('    {"%s", &dcp_m4_panel_%s, report_%d, sizeof(report_%d), %s, {%s}},' % (
            name, profile, index, index, '0' if mode else '-EINVAL', expected))
    return (production(root) + TIMING_SHIMS +
            header_body((root / APPLE / 'dcp-m4-timing.h').read_text()) +
            '\n'.join(arrays) + TIMING_MAIN % '\n'.join(rows))


def abi_panel_split(root):
    """Verify firmware ABI vs panel DT separation and panel-less external swaps."""
    iomfb_src = (root / APPLE / 'iomfb_m4.c').read_text()
    assert 'of_machine_is_compatible' not in iomfb_src, \
        'iomfb_m4.c must not select panel or ABI by machine compatible'
    for dts_name, panel_compat in (
        ('arch/arm64/boot/dts/apple/t8132-j713.dts', 'apple,panel-j713'),
        ('arch/arm64/boot/dts/apple/t8132-j715.dts', 'apple,panel-j715'),
        ('arch/arm64/boot/dts/apple/t8132-j604.dts', 'apple,panel-j604'),
    ):
        dts_text = (root / dts_name).read_text()
        assert ('"%s"' % panel_compat) in dts_text, \
            '%s missing panel compatible %s' % (dts_name, panel_compat)

    test_main = r'''
int main(void)
{
    const u32 v2662[3] = { 26, 6, 2 };
    const u32 v2661[3] = { 26, 6, 1 };
    const u32 v2720[3] = { 27, 2, 0 };
    const u32 vzero[3] = { 0, 0, 0 };
    unsigned char swap_buf[0x1bd8];
    struct dcp_m4_frame ext_frame = {
        .dva = 0x10012340000ULL, .backing_size = 0x4000000,
        .width = 3840, .height = 2160, .stride = 3840 * 4,
        .format = DCP_M4_XRGB8888,
    };
    struct dcp_m4_upper upper = { .index = 1 };
    struct dcp_m4_timing timing;

    /* Firmware ABI lookup is keyed strictly on firmware version. */
    assert(dcp_m4_abi_for_version(v2662) == &dcp_m4_abi_26_6_2);
    assert(dcp_m4_abi_for_version(v2661) == NULL);
    assert(dcp_m4_abi_for_version(v2720) == NULL);
    assert(dcp_m4_abi_for_version(vzero) == NULL);

    /* Panel lookup is keyed strictly on panel DT compatible, never machine. */
    assert(dcp_m4_panel_for_compat("apple,panel-j713") == &dcp_m4_panel_j713);
    assert(dcp_m4_panel_for_compat("apple,panel-j715") == &dcp_m4_panel_j715);
    assert(dcp_m4_panel_for_compat("apple,panel-j604") == &dcp_m4_panel_j604);
    assert(dcp_m4_panel_for_compat("apple,j713") == NULL);
    assert(dcp_m4_panel_for_compat("apple,j715") == NULL);
    assert(dcp_m4_panel_for_compat("apple,j604") == NULL);
    assert(dcp_m4_panel_for_compat("apple,panel-unknown") == NULL);
    assert(dcp_m4_panel_for_compat(NULL) == NULL);

    /* Legacy DT fallback matches previously shipped &dcp dimensions only. */
    assert(dcp_m4_panel_for_dimensions(290, 189) == &dcp_m4_panel_j713);
    assert(dcp_m4_panel_for_dimensions(327, 211) == &dcp_m4_panel_j715);
    assert(dcp_m4_panel_for_dimensions(302, 196) == &dcp_m4_panel_j604);
    assert(dcp_m4_panel_for_dimensions(0, 0) == NULL);
    assert(dcp_m4_panel_for_dimensions(327, 196) == NULL);
    assert(dcp_m4_panel_for_dimensions(200, 100) == NULL);

    /* External DCPs work with firmware ABI alone and no internal panel. */
    dcp_m4_abi = &dcp_m4_abi_26_6_2;
    dcp_m4_panel = NULL;
    assert(dcp_m4_swap_encode_on(swap_buf, DCP_M4_SWAP_SIZE, 1, true,
                                 &ext_frame, NULL, 0, false, 0,
                                 dcp_m4_frame_check_ext, 3840, 2160) == 0);
    /* Internal-panel helpers fail closed without a panel. */
    assert(dcp_m4_frame_check(&ext_frame) == -ENODEV);
    assert(dcp_m4_upper_check(&upper) == -ENODEV);
    assert(dcp_m4_swap_encode_full(swap_buf, DCP_M4_SWAP_SIZE, 1, true,
                                   &ext_frame, NULL, 0, false, 0,
                                   dcp_m4_frame_check) == -ENODEV);
    assert(dcp_m4_parse_timing(swap_buf, 16, &timing) == -ENODEV);

    /* Without a qualified firmware ABI, even external swaps fail closed. */
    dcp_m4_abi = NULL;
    assert(dcp_m4_swap_encode_on(swap_buf, 0x1bd8, 1, true,
                                 &ext_frame, NULL, 0, false, 0,
                                 dcp_m4_frame_check_ext, 3840, 2160) == -ENODEV);
    assert(dcp_m4_swap_complete(swap_buf, 0x730, 1) == -EMSGSIZE);

    return 0;
}
'''
    return (production(root) + TIMING_SHIMS +
            header_body((root / APPLE / 'dcp-m4-timing.h').read_text()) +
            test_main)
