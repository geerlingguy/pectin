// The reflection objects that Metal returns with a pipeline, made of its own classes. The shader functions'
// AIR has the names, slots and types (air_reflect.h). SceneKit binds its buffers by them.
#pragma once
#include "air_reflect.h"

enum { REFLECT_OPTIONS = 1 | 2 };  // MTLPipelineOptionBindingInfo and BufferTypeInfo. Metal does the same for both.

@interface NSObject (PectinReflection)
- (id)initWithDataType:(NSUInteger)type;
- (id)initWithMembers:(id *)members count:(NSUInteger)count typeName:(NSString *)name;
- (id)initWithName:(NSString *)name offset:(NSUInteger)offset dataType:(NSUInteger)type pixelFormat:(NSUInteger)format
           aluType:(NSUInteger)alu indirectArgumentIndex:(NSUInteger)index render_target:(NSUInteger)target
raster_order_group:(NSUInteger)group details:(id)details;
- (id)initWithArrayLength:(NSUInteger)length elementType:(NSUInteger)type stride:(NSUInteger)stride
              pixelFormat:(NSUInteger)format aluType:(NSUInteger)alu details:(id)details;
- (id)initWithDataType:(NSUInteger)type textureType:(NSUInteger)texture access:(NSUInteger)access isDepthTexture:(BOOL)depth;
- (id)initWithElementType:(NSUInteger)type elementTypeDescription:(id)element access:(NSUInteger)access
                alignment:(NSUInteger)align dataSize:(NSUInteger)size elementIsIndirectArgumentBuffer:(BOOL)argument
         isConstantBuffer:(BOOL)constant;
- (id)initWithName:(NSString *)name type:(NSUInteger)type access:(NSUInteger)access index:(NSUInteger)index
            active:(BOOL)active arrayLength:(NSUInteger)length;
- (id)initWithName:(NSString *)name type:(NSUInteger)type access:(NSUInteger)access isActive:(BOOL)active
     locationIndex:(NSUInteger)index arraySize:(NSUInteger)count dataType:(NSUInteger)data
       pixelFormat:(NSUInteger)format aluType:(NSUInteger)alu isConstantBuffer:(BOOL)constant
          dataSize:(NSUInteger)size alignment:(NSUInteger)align;
- (id)initWithName:(NSString *)name access:(NSUInteger)access isActive:(BOOL)active locationIndex:(NSUInteger)index
         arraySize:(NSUInteger)count dataType:(NSUInteger)data textureType:(NSUInteger)type isDepthTexture:(BOOL)depth;
- (id)initWithName:(NSString *)name type:(NSUInteger)type access:(NSUInteger)access isActive:(BOOL)active
     locationIndex:(NSUInteger)index arraySize:(NSUInteger)count dataType:(NSUInteger)data
          dataSize:(NSUInteger)size alignment:(NSUInteger)align;
- (void)setArgumentIndexStride:(NSUInteger)stride;
- (void)setStructType:(id)type doRetain:(BOOL)retain;
- (void)setIsArgument:(BOOL)argument;
- (void)setVertexDescriptorBuffer:(BOOL)buffer;
@end

typedef struct objc_ivar *Ivar;
extern Ivar class_getInstanceVariable(Class cls, const char *name);
extern void object_setIvar(id object, Ivar ivar, id value);
extern Class object_getClass(id object);
extern ptrdiff_t ivar_getOffset(Ivar ivar);

static NSString *reflect_string(const char *text) {
    NSString *string = [NSString stringWithUTF8String:text];
    return string ? string : @"";
}

enum { REFLECT_STRUCT = 1, REFLECT_ARRAY = 2, REFLECT_TEXTURE = 58, REFLECT_POINTER = 60 };  // MTLDataType

// How many [[id(n)]] a field of an argument buffer takes
static uint32_t reflect_ids(const struct mf_air_type *type) {
    if (type->data_type == REFLECT_ARRAY) return type->length * (type->element ? reflect_ids(type->element) : 1);
    uint32_t ids = 1;
    for (uint32_t i = 0; type->data_type == REFLECT_STRUCT && i < type->member_count; ++i) {
        const uint32_t end = type->members[i].id + reflect_ids(&type->members[i].type);
        if (end > ids) ids = end;
    }
    return ids;
}

// All of these return an object that the caller owns. argument: in an argument buffer
static id reflect_type(const struct mf_air_type *type, BOOL argument);

static id reflect_struct(const struct mf_air_type *type, BOOL argument) {
    id *members = calloc(type->member_count + 1, sizeof *members);
    if (!members) return nil;
    for (uint32_t i = 0; i < type->member_count; ++i) {
        const struct mf_air_member *member = &type->members[i];
        id details = reflect_type(&member->type, argument);
        members[i] = [[objc_getClass("MTLStructMemberInternal") alloc]
            initWithName:reflect_string(member->name) offset:member->offset dataType:member->type.data_type pixelFormat:0
            aluType:0 indirectArgumentIndex:member->id render_target:0 raster_order_group:0 details:details];
        [details release];
    }
    id result = [[objc_getClass("MTLStructTypeInternal") alloc] initWithMembers:members count:type->member_count
                                                                       typeName:reflect_string(type->name)];
    for (uint32_t i = 0; i < type->member_count; ++i) [members[i] release];
    free(members);
    return result;
}

// Numbers and samplers have no object.
static id reflect_type(const struct mf_air_type *type, BOOL argument) {
    if (type->data_type == REFLECT_STRUCT) return reflect_struct(type, argument);
    if (type->data_type == REFLECT_TEXTURE)
        return [[objc_getClass("MTLTextureReferenceTypeInternal") alloc] initWithDataType:type->texel_type
            textureType:type->texture_type access:type->access isDepthTexture:type->depth != 0];
    if (type->data_type == REFLECT_POINTER) {
        id element = type->element ? reflect_type(type->element, type->argument_buffer != 0) : nil;
        id pointer = [[objc_getClass("MTLPointerTypeInternal") alloc] initWithElementType:type->element_type
            elementTypeDescription:element access:type->access alignment:type->align dataSize:type->size
            elementIsIndirectArgumentBuffer:type->argument_buffer != 0 isConstantBuffer:type->constant != 0];
        [element release];
        return pointer;
    }
    if (type->data_type != REFLECT_ARRAY) return nil;
    id element = type->element ? reflect_type(type->element, argument) : nil;
    id result = [[objc_getClass("MTLArrayTypeInternal") alloc] initWithArrayLength:type->length elementType:type->element_type
        stride:type->stride pixelFormat:0 aluType:0 details:element];
    if (argument) [result setArgumentIndexStride:type->element ? reflect_ids(type->element) : 1];
    [element release];
    return result;
}

static id reflect_binding(const struct mf_air_binding *b) {
    NSString *name = reflect_string(b->name);
    id binding = nil;
    switch (b->kind) {
    case MF_AIR_BUFFER:
        binding = [[objc_getClass("MTLBufferBindingInternal") alloc] initWithName:name type:0 access:b->access isActive:b->used != 0
            locationIndex:b->index arraySize:b->count dataType:b->type.data_type pixelFormat:0 aluType:0
            isConstantBuffer:b->constant != 0 dataSize:b->size alignment:b->align];
        break;
    case MF_AIR_THREADGROUP_MEMORY:
        binding = [[objc_getClass("MTLThreadgroupMemoryBindingInternal") alloc] initWithName:name type:1 access:b->access
            isActive:b->used != 0 locationIndex:b->index arraySize:b->count dataType:b->type.data_type
            dataSize:b->size alignment:b->align];
        break;
    case MF_AIR_TEXTURE:
        binding = [[objc_getClass("MTLTextureBindingInternal") alloc] initWithName:name access:b->access isActive:b->used != 0
            locationIndex:b->index arraySize:b->count dataType:b->type.texel_type textureType:b->type.texture_type
            isDepthTexture:b->type.depth != 0];
        break;
    case MF_AIR_SAMPLER:
        binding = [[objc_getClass("MTLBindingInternal") alloc] initWithName:name type:3 access:b->access index:b->index
            active:b->used != 0 arrayLength:b->count];
        break;
    }
    if (b->type.data_type == REFLECT_STRUCT) {
        id type = reflect_struct(&b->type, b->argument_buffer != 0);
        [binding setStructType:type doRetain:YES];
        [type release];
    }
    [binding setIsArgument:YES];
    return binding;
}

// The buffers of the vertex descriptor, numbered in the order of their slots. One is used if the
// function has an [[attribute(n)]] input in it.
static void reflect_vertex_buffers(id descriptor, uint32_t attributes, id list) {
    uint32_t present = 0, used = 0;
    id vertex = [descriptor vertexDescriptor];
    for (uint32_t i = 0; i < 31; ++i) {
        id attribute = [[vertex attributes] objectAtIndexedSubscript:i];
        const NSUInteger slot = [attribute bufferIndex];
        if (![attribute format] || slot > 30) continue;
        present |= 1u << slot;
        if (attributes >> i & 1u) used |= 1u << slot;
    }
    for (uint32_t slot = 0, number = 0; slot < 31; ++slot) {
        if (!(present >> slot & 1u)) continue;
        char name[32];
        snprintf(name, sizeof name, "vertexBuffer.%u", number++);
        id binding = [[objc_getClass("MTLBufferBindingInternal") alloc] initWithName:reflect_string(name) type:0 access:0
            isActive:used >> slot & 1u locationIndex:slot arraySize:1 dataType:1 pixelFormat:0 aluType:0 isConstantBuffer:NO
            dataSize:[[[vertex layouts] objectAtIndexedSubscript:slot] stride] alignment:4];
        [binding setVertexDescriptorBuffer:YES];
        [list addObject:binding];
        [binding release];
    }
}

// Append the function's own bindings to the list. NO if its AIR can't be read.
static BOOL reflect_function(id function, id descriptor, id list) {
    id bitcode = [function respondsToSelector:@selector(bitcodeData)] ? [function bitcodeData] : nil;
    if (!bitcode) return NO;
    char why[160] = "";
    NSString *name = [function name];
    struct mf_air_reflection *reflection = mf_air_reflect([bitcode bytes], [bitcode length], name ? [name UTF8String] : NULL,
                                                          why, sizeof why);
    if (!reflection) return NO;
    if (descriptor) reflect_vertex_buffers(descriptor, reflection->attributes, list);
    for (uint32_t i = 0; i < reflection->count; ++i) {
        id binding = reflect_binding(&reflection->bindings[i]);
        [list addObject:binding];
        [binding release];
    }
    mf_air_reflection_free(reflection);
    return YES;
}

// The object owns the list from here on.
static void reflect_store(id reflection, const char *ivar, id list) {
    object_setIvar(reflection, class_getInstanceVariable(object_getClass(reflection), ivar), [list copy]);
}

static void reflect_number(id reflection, const char *ivar, uint64_t value, size_t size) {
    Ivar field = class_getInstanceVariable(object_getClass(reflection), ivar);
    if (field) memcpy((uint8_t *)(void *)reflection + ivar_getOffset(field), &value, size);
}

// Autoreleased, like Metal's. nil without options, and if a function has no AIR.
static id reflect_render_pipeline(id descriptor, NSUInteger options) {
    if (!(options & REFLECT_OPTIONS)) return nil;
    id vertex = [descriptor vertexFunction], fragment = [descriptor fragmentFunction];
    id vertex_list = [objc_getClass("NSMutableArray") array], fragment_list = [objc_getClass("NSMutableArray") array];
    if (!vertex || !reflect_function(vertex, descriptor, vertex_list) ||
        (fragment && !reflect_function(fragment, nil, fragment_list)))
        return nil;
    id reflection = [[objc_getClass("MTLRenderPipelineReflectionInternal") alloc] init];
    if (!reflection) return nil;
    reflect_store(reflection, "_vertexBindings", vertex_list);
    reflect_store(reflection, "_vertexArguments", vertex_list);
    reflect_store(reflection, "_fragmentBindings", fragment_list);
    reflect_store(reflection, "_fragmentArguments", fragment_list);
    reflect_number(reflection, "_printStyle", 1 | 2, sizeof(uint64_t));  // -description shows both functions
    reflect_number(reflection, "_traceBufferIndex", UINT32_MAX, sizeof(uint32_t));  // none
    return [reflection autorelease];
}

static id reflect_compute_pipeline(id function, NSUInteger options) {
    if (!function || !(options & REFLECT_OPTIONS)) return nil;
    id list = [objc_getClass("NSMutableArray") array];
    if (!reflect_function(function, nil, list)) return nil;
    id reflection = [[objc_getClass("MTLComputePipelineReflectionInternal") alloc] init];
    if (!reflection) return nil;
    reflect_store(reflection, "_bindings", list);
    reflect_store(reflection, "_arguments", list);
    reflect_number(reflection, "_traceBufferIndex", UINT32_MAX, sizeof(uint32_t));
    return [reflection autorelease];
}
