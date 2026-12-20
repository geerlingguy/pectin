#pragma once
#include <stdint.h>

/* The generic fragment descriptor and the compiled fragment name encode
 * the same operation. Keep the two forms together. */
enum { RV_BF_NONE, RV_BF_VCM, RV_BF_SDFU, RV_BF_CDG, RV_BF_DRK, RV_BF_ADC, RV_BF_PLUSD };
static const struct { char token[5]; uint8_t function; } fragment_blends[] = {
    [RV_BF_VCM]   = {"Bvcm", 43},
    [RV_BF_SDFU]  = {"Bdfu", 58},
    [RV_BF_CDG]   = {"Bcdg", 32},
    [RV_BF_DRK]   = {"Bdrk", 30},
    [RV_BF_ADC]   = {"Badc", 61},
    [RV_BF_PLUSD] = {"Bpld", 26},
};

static inline int fragment_blend_code(unsigned code) {
    for (unsigned i = 1; i < sizeof(fragment_blends) / sizeof(*fragment_blends); ++i)
        if (fragment_blends[i].function == code) return (int)i;
    return RV_BF_NONE;
}

static inline int fragment_blend_token(const char *token) {
    for (unsigned i = 1; i < sizeof(fragment_blends) / sizeof(*fragment_blends); ++i)
        if (!__builtin_memcmp(token, fragment_blends[i].token, 4)) return (int)i;
    return RV_BF_NONE;
}

/* Metal add with factors one and oneMinusSourceAlpha, for RGB and alpha. */
static inline int fragment_source_over(unsigned src, unsigned dst, unsigned op,
                                       unsigned src_a, unsigned dst_a, unsigned op_a) {
    return src == 1 && dst == 5 && op == 0 && src_a == 1 && dst_a == 5 && op_a == 0;
}

/* An unmodulated distance field has alpha one. Source-over writes the
 * signed distance and normal unchanged, even inside a stretched segment. */
static inline int fragment_sdf_output(int blend_fn, int blending, int source_over,
                                      int unbounded, int opaque_field) {
    if (!blending) return blend_fn == RV_BF_NONE || blend_fn == RV_BF_SDFU;
    return blend_fn == RV_BF_NONE && source_over && unbounded && opaque_field;
}

static inline void transform_rgba(const float columns[20], const float src[4], float out[4]) {
    for (int row = 0; row < 4; ++row) {
        float value = 0;
        for (int column = 0; column < 4; ++column) {
            float term = (__fp16)(columns[4 * column + row] * src[column]);
            value = (__fp16)(value + term);
        }
        out[row] = (__fp16)(value + columns[16 + row]);
    }
    out[3] = out[3] < 0 ? 0 : out[3] > 1 ? 1 : out[3];
}

static inline uint32_t add_channels(uint32_t src, uint32_t dst) {
    uint32_t result = 0;
    for (int shift = 0; shift < 32; shift += 8) {
        unsigned sum = ((src >> shift) & 255) + ((dst >> shift) & 255);
        result |= (sum > 255 ? 255u : sum) << shift;
    }
    return result;
}

/* Blend in binary16, preserving signed and extended colour. The peak is
 * measured before masking so a preserved component still contributes. */
static inline void add_extended(__fp16 dst[4], const float src[4], unsigned mask) {
    float peak = 1.0f;
    for (int i = 0; i < 3; ++i)
        if (dst[i] > peak) peak = dst[i];
    float limit = (__fp16)(peak + 0.1590576171875f);
    for (int i = 0; i < 4; ++i) {
        if (!(mask & (8u >> i))) continue;
        float sum = (__fp16)(dst[i] + (__fp16)src[i]);
        if (i == 3) dst[i] = sum < 0 ? 0 : sum > 1 ? 1 : sum;
        else dst[i] = sum > limit ? limit : sum;
    }
}
