#include <metal_stdlib>
using namespace metal;
// what the last thread of the grid sees, and how many threads ran
kernel void grid(device uint3 *o [[buffer(0)]], device atomic_uint *ran [[buffer(1)]], uint3 i [[thread_position_in_grid]],
                 uint3 n [[threads_per_grid]], uint3 g [[threadgroups_per_grid]])
{ atomic_fetch_add_explicit(ran, 1, memory_order_relaxed); if (all(i == n - 1)) { o[0] = n; o[1] = g; } }
