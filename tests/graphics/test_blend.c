#include <assert.h>
#include "../../graphics/compositor/fragment_blend.h"

static void test_sdf_output(void) {
    /* QuartzCore uses source-over for the middle of a segmented control
     * and also writes fields with blending disabled. Both feed a glass pass. */
    int over = fragment_source_over(1, 5, 0, 1, 5, 0);
    assert(over);
    assert(fragment_sdf_output(RV_BF_NONE, 1, over, 1, 1));
    assert(fragment_sdf_output(RV_BF_NONE, 0, 0, 1, 1));
    assert(fragment_sdf_output(RV_BF_SDFU, 0, 0, 1, 1));
    assert(!fragment_sdf_output(RV_BF_SDFU, 1, over, 1, 1));
    assert(!fragment_sdf_output(RV_BF_NONE, 1, over, 0, 1));
    assert(!fragment_sdf_output(RV_BF_NONE, 1, over, 1, 0));
    assert(!fragment_sdf_output(RV_BF_NONE, 1, 0, 1, 1));
    assert(!fragment_source_over(1, 1, 0, 1, 5, 0));
    assert(!fragment_source_over(1, 5, 0, 1, 1, 0));
    assert(!fragment_source_over(1, 5, 1, 1, 5, 0));
    assert(!fragment_source_over(1, 5, 0, 1, 5, 1));
}

int main(void) {
    test_sdf_output();
    assert(fragment_blend_code(61) == RV_BF_ADC);
    assert(fragment_blend_token("BadcXhfcu") == RV_BF_ADC);
    assert(fragment_blend_code(63) == RV_BF_NONE);
    assert(fragment_blend_token("Bxxx") == RV_BF_NONE);
    for (unsigned i = 1; i < sizeof(fragment_blends) / sizeof(*fragment_blends); ++i) {
        assert(fragment_blend_code(fragment_blends[i].function) == i);
        assert(fragment_blend_token(fragment_blends[i].token) == i);
    }
    assert(add_channels(0x10ef4580u, 0xf501137fu) == 0xfff058ffu);
    __fp16 d[4] = {1.5f, 0, -0.5f, 0.75f};
    add_extended(d, (float[]){2, 1.25f, 0.25f, 0.5f}, 15);
    assert(d[0] == 1.6591796875f && d[1] == 1.25f && d[2] == -0.25f && d[3] == 1);
    add_extended(d, (float[]){1, 2, 1, -3}, 5);
    assert(d[0] == 1.6591796875f && d[1] == 1.818359375f && d[2] == -0.25f && d[3] == 0);
    const float matrix[20] = {0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0,
                              1, 0, 0, 0, -.5f, .25f, .5f, .75f};
    float out[4];
    transform_rgba(matrix, (float[]){1, .5f, .25f, 0}, out);
    assert(out[0] == -.5f && out[1] == .5f && out[2] == 1.5f && out[3] == 1);
    transform_rgba(matrix, (float[]){0, -1, 0, 1}, out);
    assert(out[0] == .5f && out[1] == .25f && out[2] == .5f && out[3] == 0);
    __fp16 black[4] = {0};
    add_extended(black, (float[]){2, -1, 0, 0}, 15);
    assert(black[0] == 1.1591796875f && black[1] == -1);
}
