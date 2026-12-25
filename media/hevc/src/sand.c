#include "sand.h"
#include <arm_neon.h>
#include <string.h>

// 32 words of three 10-bit samples to 96 samples in the high bits.
static inline void unpack(const uint8_t *src, uint16_t *dst) {
    const uint16x8_t high = vdupq_n_u16(0xffc0);
    for (unsigned i = 0; i < 4; i++, src += 32, dst += 24) {
        uint32x4_t a = vreinterpretq_u32_u8(vld1q_u8(src)), b = vreinterpretq_u32_u8(vld1q_u8(src + 16));
        uint16x8x3_t s;
        s.val[0] = vshlq_n_u16(vuzp1q_u16(vreinterpretq_u16_u32(a), vreinterpretq_u16_u32(b)), 6);
        s.val[1] = vandq_u16(vshrn_high_n_u32(vshrn_n_u32(a, 4), b, 4), high);
        s.val[2] = vandq_u16(vshrn_high_n_u32(vshrn_n_u32(a, 14), b, 14), high);
        vst3q_u16(dst, s);
    }
}
static void plane8(const uint8_t *src, uint32_t pitch, uint32_t x, uint32_t width,
                   uint8_t *dst, size_t stride, uint32_t rows) {
    for (uint32_t end = x + width; x < end;) {
        uint32_t in = x % 128, n = 128 - in < end - x ? 128 - in : end - x;
        const uint8_t *s = src + (size_t)(x / 128) * pitch + in;
        uint8_t *d = dst;
        if (n == 128) for (uint32_t r = 0; r < rows; r++, s += 128, d += stride) vst1q_u8_x4(d, vld1q_u8_x4(s)), vst1q_u8_x4(d + 64, vld1q_u8_x4(s + 64));
        else for (uint32_t r = 0; r < rows; r++, s += 128, d += stride) memcpy(d, s, n);
        dst += n;
        x += n;
    }
}
static void plane10(const uint8_t *src, uint32_t pitch, uint32_t x, uint32_t width,
                    uint8_t *dst, size_t stride, uint32_t rows) {
    for (uint32_t end = x + width; x < end;) {
        uint32_t in = x % 96, n = 96 - in < end - x ? 96 - in : end - x;
        const uint8_t *s = src + (size_t)(x / 96) * pitch;
        uint8_t *d = dst;
        if (n == 96) for (uint32_t r = 0; r < rows; r++, s += 128, d += stride) unpack(s, (uint16_t *)d);
        else for (uint32_t r = 0; r < rows; r++, s += 128, d += stride) {
            uint16_t row[96];
            unpack(s, row);
            memcpy(d, row + in, n * 2);
        }
        dst += n * 2;
        x += n;
    }
}
bool sand_convert(const struct sand_picture *p, const struct sand_planes *o, uint32_t from, uint32_t to) {
    const uint32_t samples = p->depth == 8 ? 128 : 96, bytes = p->depth == 8 ? 1 : 2;
    if ((p->depth != 8 && p->depth != 10) || !p->width || !p->height || ((p->x | p->y | p->width | p->height | from | to) & 1) ||
        from >= to || to > p->height || p->width > 8192 || p->height > 8192 || p->x > 8192 || p->y > 8192) return false;
    if (o->stride[0] < (size_t)p->width * bytes || o->stride[1] < (size_t)p->width * bytes) return false;
    const uint64_t last = (uint64_t)((p->x + p->width - 1) / samples) * p->pitch;
    const uint64_t rows = p->y + p->height;
    if (rows * 128 > p->chroma || p->chroma + rows * 64 > p->pitch || last + p->chroma + rows * 64 > p->bytes) return false;
    const uint8_t *luma = p->base + (size_t)(p->y + from) * 128;
    const uint8_t *chroma = p->base + p->chroma + (size_t)(p->y + from) * 64;
    (p->depth == 8 ? plane8 : plane10)(luma, p->pitch, p->x, p->width, o->plane[0] + from * o->stride[0], o->stride[0], to - from);
    (p->depth == 8 ? plane8 : plane10)(chroma, p->pitch, p->x, p->width, o->plane[1] + from / 2 * o->stride[1], o->stride[1], (to - from) / 2);
    return true;
}
