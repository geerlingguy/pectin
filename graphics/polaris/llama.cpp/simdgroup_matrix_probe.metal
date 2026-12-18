// Small kernels that use every simdgroup_matrix operation ggml's Metal kernels
// use (and a few neighbours), so `sweep.sh simdgroup_matrix_probe.metal
// --air-dir DIR` shows the AIR Metal emits for them.
#include <metal_stdlib>
using namespace metal;

kernel void probe_mm_f32(device const float *a [[buffer(0)]],
                         device const float *b [[buffer(1)]],
                         device float *c [[buffer(2)]],
                         threadgroup float *tg [[threadgroup(0)]],
                         ushort tiitg [[thread_index_in_threadgroup]]) {
    tg[tiitg] = a[tiitg];
    tg[64 + tiitg] = b[tiitg];
    threadgroup_barrier(mem_flags::mem_threadgroup);
    simdgroup_float8x8 ma, mb, mc = make_filled_simdgroup_matrix<float, 8>(0.f);
    simdgroup_load(ma, tg, 8, 0, false);
    simdgroup_load(mb, tg + 64, 8, 0, true);
    simdgroup_multiply_accumulate(mc, ma, mb, mc);
    simdgroup_store(mc, c, 8, 0, false);
}

kernel void probe_mm_f16(device const half *a [[buffer(0)]],
                         device const float *b [[buffer(1)]],
                         device float *c [[buffer(2)]],
                         threadgroup half *tga [[threadgroup(0)]],
                         threadgroup float *tgb [[threadgroup(1)]],
                         ushort tiitg [[thread_index_in_threadgroup]]) {
    tga[tiitg] = a[tiitg];
    tgb[tiitg] = b[tiitg];
    threadgroup_barrier(mem_flags::mem_threadgroup);
    simdgroup_half8x8 ma;
    simdgroup_float8x8 mb, mc = make_filled_simdgroup_matrix<float, 8>(1.f);
    simdgroup_load(ma, tga + 8, 16, ulong2(0, 0), false);
    simdgroup_load(mb, tgb, 8, 0, false);
    simdgroup_multiply_accumulate(mc, mb, ma, mc);
    simdgroup_barrier(mem_flags::mem_none);
    simdgroup_store(mc, tgb, 8, 0, false);
    threadgroup_barrier(mem_flags::mem_threadgroup);
    c[tiitg] = tgb[tiitg];
}

kernel void probe_mm_device(device const float *a [[buffer(0)]],
                            device float *c [[buffer(1)]],
                            constant ulong &n [[buffer(2)]],
                            ushort tiitg [[thread_index_in_threadgroup]]) {
    simdgroup_float8x8 ma, mc;
    simdgroup_load(ma, a, n, ulong2(8, 0), false);
    simdgroup_multiply(mc, ma, ma);
    mc.thread_elements()[0] += 1.0f;
    simdgroup_store(mc, c + 64 * tiitg, n, ulong2(0, 8), true);
}
