// SPDX-License-Identifier: MIT
// Builds render pipelines from a metallib and prints the driver's error text.
// clang -fobjc-arc -framework Foundation -framework Metal pipeline_errors.m -o pipeline_errors
// ./pipeline_errors FILE.metallib [vertex function ...]     no names: list the functions
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

static id<MTLFunction> load(id<MTLLibrary> lib, NSString *name) {
    id<MTLFunction> plain = [lib newFunctionWithName:name];
    if (!plain) { printf("  %s: not in the library\n", name.UTF8String); return nil; }
    MTLFunctionConstantValues *v = [MTLFunctionConstantValues new];
    uint8_t zero[64] = {0};
    for (MTLFunctionConstant *c in plain.functionConstantsDictionary.allValues) {
        printf("  constant %lu %s type %lu%s\n", (unsigned long)c.index, c.name.UTF8String,
               (unsigned long)c.type, c.required ? " required" : "");
        [v setConstantValue:zero type:c.type atIndex:c.index];
    }
    if (!plain.functionConstantsDictionary.count) return plain;
    NSError *e = nil;
    id<MTLFunction> f = [lib newFunctionWithName:name constantValues:v error:&e];
    if (!f) printf("  %s: specialising failed: %s\n", name.UTF8String, e.localizedDescription.UTF8String);
    return f;
}

static MTLVertexFormat format_for(MTLDataType t) {
    switch (t) {
    case MTLDataTypeFloat: return MTLVertexFormatFloat;
    case MTLDataTypeFloat2: return MTLVertexFormatFloat2;
    case MTLDataTypeFloat3: return MTLVertexFormatFloat3;
    case MTLDataTypeUInt: return MTLVertexFormatUInt;
    case MTLDataTypeUInt2: return MTLVertexFormatUInt2;
    case MTLDataTypeUInt4: return MTLVertexFormatUInt4;
    default: return MTLVertexFormatFloat4;
    }
}

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc < 2) return 2;
        printf("default device: %s\n", MTLCreateSystemDefaultDevice().name.UTF8String);
        for (id<MTLDevice> dev in MTLCopyAllDevices()) {
        printf("#### %s\n", dev.name.UTF8String);
        NSError *e = nil;
        id<MTLLibrary> lib = [dev newLibraryWithURL:[NSURL fileURLWithPath:@(argv[1])] error:&e];
        if (!lib) { printf("library: %s\n", e.localizedDescription.UTF8String); continue; }
        if (argc == 2) {
            for (NSString *n in lib.functionNames) printf("%s\n", n.UTF8String);
            return 0;
        }
        for (int i = 2; i < argc; i++) {
            printf("== %s\n", argv[i]);
            id<MTLFunction> f = load(lib, @(argv[i]));
            if (!f) continue;
            MTLRenderPipelineDescriptor *p = [MTLRenderPipelineDescriptor new];
            p.vertexFunction = f;
            p.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
            p.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
            MTLVertexDescriptor *vd = [MTLVertexDescriptor new];
            for (MTLVertexAttribute *a in f.vertexAttributes) {
                printf("  attribute %lu %s type %lu active %d\n", (unsigned long)a.attributeIndex,
                       a.name.UTF8String, (unsigned long)a.attributeType, a.active);
                vd.attributes[a.attributeIndex].format = format_for(a.attributeType);
                vd.attributes[a.attributeIndex].bufferIndex = 30;
                vd.attributes[a.attributeIndex].offset = 16 * a.attributeIndex;
                vd.layouts[30].stride = 512;
            }
            if (f.vertexAttributes.count) p.vertexDescriptor = vd;
            e = nil;
            id<MTLRenderPipelineState> s = [dev newRenderPipelineStateWithDescriptor:p error:&e];
            printf("  RESULT %s\n", s ? "ok" : e.localizedDescription.UTF8String);
        }
        }
    }
    return 0;
}
