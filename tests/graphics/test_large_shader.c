/* A large branchy fragment shader must compile to the same program with and without extra
 * strategy threads. */
#include "broadcom/compiler/v3d_compiler.h"
#include "compiler/nir/nir_builder.h"
#include "nir_options.h"

enum { Sections = 200, Live = 90, Modes = 4096, Weights = 8192 };

static unsigned pick(unsigned n)
{
    static unsigned seed = 12345;
    seed = seed * 1103515245u + 12345u;
    return (seed >> 16) % n;
}

static nir_def *constant(nir_builder *b, unsigned offset)
{
    return nir_load_ubo(b, 1, 32, nir_imm_int(b, 1), nir_imm_int(b, offset),
                        .align_mul = 4, .range_base = 0, .range = 65536);
}

static unsigned slots(const struct glsl_type *type, bool bindless)
{
    return glsl_count_attribute_slots(type, false);
}

/* Every section is optional at run time and changes a few of the live values, like the modes of
 * an uber shader. */
static nir_shader *build(void)
{
    nir_builder builder = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT, &pectin_v3d71_options, "large");
    nir_builder *b = &builder;
    nir_shader *s = b->shader;
    nir_variable *v[Live];
    s->info.num_ubos = 2;
    s->info.internal = false;
    for (unsigned i = 0; i < Live; ++i) {
        v[i] = nir_local_variable_create(b->impl, glsl_float_type(), "v");
        nir_store_var(b, v[i], constant(b, 16 * i), 1);
    }
    for (unsigned section = 0; section < Sections; ++section) {
        nir_def *modes = constant(b, Modes + 4 * (section / 32));
        nir_push_if(b, nir_ine_imm(b, nir_iand_imm(b, modes, 1u << (section % 32)), 0));
        for (unsigned k = 0; k < 6; ++k) {
            nir_def *x = nir_load_var(b, v[pick(Live)]), *y = nir_load_var(b, v[pick(Live)]);
            nir_def *z = nir_load_var(b, v[pick(Live)]);
            nir_def *w = k & 1 ? nir_fsqrt(b, nir_fabs(b, z))
                               : nir_fmin(b, z, nir_fmul(b, x, constant(b, Weights + 4 * pick(512))));
            nir_def *r = nir_fadd(b, nir_fmul(b, x, y), w);
            if (k == 3) {
                nir_push_if(b, nir_flt(b, x, y));
                nir_store_var(b, v[pick(Live)], r, 1);
                nir_push_else(b, NULL);
                nir_store_var(b, v[pick(Live)], nir_fneg(b, r), 1);
                nir_pop_if(b, NULL);
            } else {
                nir_store_var(b, v[pick(Live)], r, 1);
            }
        }
        nir_pop_if(b, NULL);
    }
    nir_def *color[4];
    for (unsigned c = 0; c < 4; ++c) {
        color[c] = nir_load_var(b, v[c]);
        for (unsigned i = c + 4; i < Live; i += 4)
            color[c] = nir_fadd(b, nir_fmul_imm(b, color[c], 1.5), nir_load_var(b, v[i]));
    }
    nir_variable *out = nir_variable_create(s, nir_var_shader_out, glsl_vec4_type(), "color");
    out->data.location = FRAG_RESULT_DATA0;
    nir_store_var(b, out, nir_vec4(b, color[0], color[1], color[2], color[3]), 15);
    nir_lower_vars_to_ssa(s);
    nir_assign_io_var_locations(s, nir_var_shader_out);
    nir_lower_io(s, nir_var_shader_out, slots, 0);
    nir_lower_alu_to_scalar(s, NULL, NULL);
    v3d_optimize_nir(NULL, s);
    nir_shader_gather_info(s, nir_shader_get_entrypoint(s));
    return s;
}

static void quiet(const char *message, void *data)
{
}

int main(void)
{
    struct v3d_device_info dev = {
        .ver = 71, .vpm_size = 65536, .qpu_count = 12, .clipper_xy_granularity = 64,
        .cle_readahead = 1024, .page_size = 16384, .max_framebuffer_size = 8192, .max_render_targets = 8,
    };
    struct v3d_fs_key key = { .cbufs = 1, .logicop_func = PIPE_LOGICOP_COPY };
    key.color_fmt[0].format = PIPE_FORMAT_R8G8B8A8_UNORM;
    for (int c = 0; c < 4; ++c)
        key.color_fmt[0].swizzle[c] = c;
    glsl_type_singleton_init_or_ref();
    struct v3d_compiler *compiler = (struct v3d_compiler *)v3d_compiler_init(&dev, 0);
    nir_shader *shader = build();
    uint64_t *code[2];
    uint32_t size[2];
    struct v3d_prog_data *data[2];
    for (int i = 0; i < 2; ++i) {
        compiler->strategy_threads = i ? 3 : 0;
        code[i] = v3d_compile(compiler, &key.base, &data[i], shader, quiet, NULL, 0, 0, &size[i]);
        if (!code[i]) {
            puts("the shader does not compile");
            return 1;
        }
    }
    const struct v3d_uniform_list *a = &data[0]->uniforms, *b = &data[1]->uniforms;
    const bool same = size[0] == size[1] && !memcmp(code[0], code[1], size[0]) && a->count == b->count &&
                      !memcmp(a->data, b->data, a->count * sizeof(*a->data)) &&
                      !memcmp(a->contents, b->contents, a->count * sizeof(*a->contents));
    printf("%s %u instructions, strategy %u, %u spills with and without strategy threads\n",
           same ? "PASS" : "FAIL", size[0] / 8, data[0]->compile_strategy_idx, data[0]->tmu_spills);
    for (int i = 0; i < 2; ++i) {
        free(code[i]);
        ralloc_free(data[i]);
    }
    ralloc_free(shader);
    v3d_compiler_free(compiler);
    glsl_type_singleton_decref();
    return !same;
}
