// Compare the same strict Metal compute program on Apple silicon and V3D.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <math.h>

enum { Lanes = 256, Fields = 24 };
static NSString *source =
    @"#include <metal_stdlib>\nusing namespace metal;\n"
     "kernel void arithmetic(device const uint4 *input [[buffer(0)]],"
     " device uint *out [[buffer(1)]], uint i [[thread_position_in_grid]]) {"
     " uint4 v=input[i]; uint p=i*24;"
     " half x=as_type<half>(ushort(v.x)), y=as_type<half>(ushort(v.y));"
     " out[p]=as_type<ushort>(x+y); out[p+1]=as_type<ushort>(x-y);"
     " out[p+2]=as_type<ushort>(x*y); out[p+3]=as_type<ushort>(min(x,y));"
     " out[p+4]=as_type<ushort>(max(x,y)); out[p+5]=as_type<ushort>(abs(x));"
     " out[p+6]=as_type<ushort>(-x); out[p+7]=as_type<ushort>(half(int(v.z)));"
     " out[p+8]=as_type<ushort>(half(v.w));"
     " out[p+9]=(v.z & 0x00ffffffu)*(v.w & 0x00ffffffu);"
     " out[p+10]=v.z*v.w; out[p+11]=isinf(x+y) ? 1u : 0u;"
     " uint lane = v.w & 255u;"
     " out[p+12]=simd_sum(lane); out[p+13]=simd_prefix_exclusive_sum(lane);"
     " out[p+14]=simd_prefix_inclusive_sum(lane); out[p+15]=simd_shuffle_xor(lane,ushort(1));"
     " uint2 next=simd_shuffle_down(uint2(lane,v.w),ushort(1));"
     " uint prev=simd_shuffle_up(lane,ushort(1));"
     " out[p+16]=(i%16==15)?0:next.x; out[p+17]=(i%16==15)?0:next.y;"
     " out[p+18]=(i%16==0)?0:prev; out[p+19]=simd_shuffle(lane,ushort(7));"
     // Apple's compiler turns these pairs of shifts into llvm.fshl and llvm.fshr
     " uint n = v.w & 31u; ulong w = ulong(v.w) << 32 | v.z;"
     " out[p+20]=(v.z << n) | (v.z >> (-n & 31u)); out[p+21]=(v.z >> n) | (v.z << (-n & 31u));"
     " out[p+22]=(v.z << 7) | (v.w >> 25); out[p+23]=uint(((w << 11) | (w >> 53)) >> 32); }";

static uint32_t bits(_Float16 value) {
    uint16_t u;
    memcpy(&u, &value, sizeof(u));
    return u;
}

int main(void) {
    @autoreleasepool {
        id<MTLDevice> device = MTLCreateSystemDefaultDevice();
        MTLCompileOptions *options = [MTLCompileOptions new];
        options.mathMode = MTLMathModeSafe;
        NSError *error = nil;
        id<MTLLibrary> lib = [device newLibraryWithSource:source options:options error:&error];
        if (!lib) { NSLog(@"Metal library error %@", error); return 1; }
        id<MTLComputePipelineState> pipeline = [device newComputePipelineStateWithFunction:
            [lib newFunctionWithName:@"arithmetic"] error:&error];
        if (!pipeline) { NSLog(@"Pipeline error %@", error); return 1; }

        static const _Float16 values[] = { -65504, -32768, -2050, -1.5, -1, -0.5,
            -0.125, -0.0625, 0.03125, 0.375, 0.75, 1, 1.5, 2048, 32768, 65504 };
        static const uint32_t integers[] = { 0, 1, 2047, 2048, 2049, 2051, 4095, 65504,
            65519, 65520, 0x7fffff, 0xffffff, 0x1000001, 0xffffffff, 0xfffff7ff, 0x80000000 };
        uint32_t inputs[Lanes][4], expected[Lanes][Fields];
        for (unsigned i = 0; i < Lanes; i++) {
            float x = values[i / 16], y = values[i % 16];
            uint32_t a = integers[i / 16], b = integers[i % 16];
            uint32_t v[] = { bits(x), bits(y), a, b };
            memcpy(inputs[i], v, sizeof(v));
            // Exactly 16 active lanes on both native 16- and 32-wide GPUs.
            uint32_t prefix = 0, total = 0;
            for (unsigned j = 0; j < 16; ++j) {
                total += integers[j] & 255;
                if (j < i % 16) prefix = total;
            }
            uint32_t r[] = { bits(x+y), bits(x-y), bits(x*y), bits(fminf(x,y)), bits(fmaxf(x,y)),
                bits(fabsf(x)), bits(-x), bits((int32_t)a), bits(b), (a & 0xffffff) * (b & 0xffffff),
                a*b, !!isinf((float)(_Float16)(x+y)), total, prefix, prefix + (b & 255),
                integers[(i % 16) ^ 1] & 255,
                i%16 == 15 ? 0 : integers[i%16+1] & 255, i%16 == 15 ? 0 : integers[i%16+1],
                i%16 == 0 ? 0 : integers[i%16-1] & 255, integers[7] & 255,
                a << (b & 31) | a >> (-b & 31), a >> (b & 31) | a << (-b & 31), a << 7 | b >> 25,
                b << 11 | a >> 21 };
            _Static_assert(sizeof(r) == sizeof(expected[i]), "missing arithmetic reference");
            memcpy(expected[i], r, sizeof(r));
        }
        id<MTLBuffer> in = [device newBufferWithBytes:inputs length:sizeof(inputs) options:MTLResourceStorageModeShared];
        id<MTLBuffer> out = [device newBufferWithLength:sizeof(expected) options:MTLResourceStorageModeShared];
        id<MTLCommandQueue> queue = [device newCommandQueue];
        id<MTLCommandBuffer> command = [queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
        if (!in || !out || !encoder) return 1;
        memset(out.contents, 0xa5, sizeof(expected));
        [encoder setComputePipelineState:pipeline];
        [encoder setBuffer:in offset:0 atIndex:0];
        [encoder setBuffer:out offset:0 atIndex:1];
        [encoder dispatchThreadgroups:MTLSizeMake(Lanes/16,1,1) threadsPerThreadgroup:MTLSizeMake(16,1,1)];
        [encoder endEncoding];
        [command commit];
        [command waitUntilCompleted];
        if (command.status != MTLCommandBufferStatusCompleted) { NSLog(@"%@", command.error); return 1; }
        const uint32_t (*result)[Fields] = out.contents;
        unsigned errors = 0;
        for (unsigned f = 0; f < Fields; f++) {
            unsigned misses = 0;
            for (unsigned i = 0; i < Lanes; i++) {
                if (result[i][f] == expected[i][f]) continue;
                if (!misses++) printf("field %u lane %u expected %08x got %08x\n", f,i,expected[i][f],result[i][f]);
            }
            if (misses) printf("field %u mismatches %u\n", f, misses);
            errors += misses;
        }
        printf("%s %u mismatches in %u values\n", device.name.UTF8String, errors, Lanes * Fields);
        return errors != 0;
    }
}
