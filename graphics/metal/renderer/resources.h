#pragma once
#include "context.h"
#include "programs.h"

// Scalar methods of the V3D user client. Import and allocation return the
// same handle, GPU virtual address and actual buffer size.
enum {
    PECTIN_MAP_COPYBACK = 3 << 8,
};

static inline bool pectin_buffer(mach_port_t connection, unsigned method, uint64_t value,
                                  PectinGpuBuffer *buffer) {
    uint64_t info[3] = {0};
    uint32_t count = 3;
    if (IOConnectCallScalarMethod(connection, method, &value, 1, info, &count) != KERN_SUCCESS)
        return false;
    *buffer = (PectinGpuBuffer){ (uint32_t)info[0], (uint32_t)info[1], info[2], NULL };
    return true;
}

static inline void pectin_buffer_action(mach_port_t connection, unsigned method, uint64_t handle) {
    IOConnectCallScalarMethod(connection, method, &handle, 1, NULL, NULL);
}

/* BO handles that were ever an IOSurface import (other processes and the kernel can read those without the
 * plug-in knowing). Never cleared: a reused handle only stays on the safe side. Handles past the map count. */
#define PECTIN_IOS_HANDLES 65536u
static uint32_t gPectinIosHandle[PECTIN_IOS_HANDLES / 32u];
static inline bool pectin_handle_was_iosurface(uint32_t handle) {
    return handle >= PECTIN_IOS_HANDLES ||
           (__atomic_load_n(&gPectinIosHandle[handle / 32u], __ATOMIC_RELAXED) >> (handle % 32u) & 1u);
}

static inline bool pectin_import(mach_port_t connection, uint32_t surface, uint32_t *handle,
                                  uint32_t *address) {
    PectinGpuBuffer buffer;
    if (!connection || !surface || !pectin_buffer(connection, PECTIN_IMPORT_SURFACE, surface, &buffer))
        return false;
    if (buffer.handle < PECTIN_IOS_HANDLES)
        __atomic_fetch_or(&gPectinIosHandle[buffer.handle / 32u], 1u << (buffer.handle % 32u), __ATOMIC_RELAXED);
    *handle = buffer.handle;
    *address = buffer.gpuVa;
    return true;
}

static inline bool pectin_allocate(mach_port_t connection, PectinGpuBuffer *buffer, uint64_t bytes) {
    PectinGpuBuffer allocated;
    if (!pectin_buffer(connection, PECTIN_CREATE_BUFFER, bytes, &allocated)) return false;
    mach_vm_address_t cpu = 0;
    mach_vm_size_t size = 0;
    const unsigned flags = kIOMapAnywhere | PECTIN_MAP_COPYBACK;
    if (IOConnectMapMemory64(connection, allocated.handle, mach_task_self(), &cpu, &size, flags)
        != KERN_SUCCESS) {
        pectin_buffer_action(connection, PECTIN_RELEASE_BUFFER, allocated.handle);
        return false;
    }
    allocated.cpu = (uint8_t *)(uintptr_t)cpu;
    *buffer = allocated;
    return true;
}

// Copy only the instruction ranges. Cache-line gaps between programs belong
// to the allocation and need no writes. Validate the entire image up front.
static inline bool pectin_upload_programs(PectinGpuBuffer buffer) {
    if (!buffer.cpu || sizeof pectin_code > buffer.size) return false;
    volatile uint64_t *words = (volatile uint64_t *)buffer.cpu;
    for (unsigned i = 0; i < sizeof pectin_uploads / sizeof *pectin_uploads; ++i) {
        const PectinUpload range = pectin_uploads[i];
        for (unsigned j = range.first_word; j < range.first_word + range.count; ++j)
            words[j] = pectin_code[j];
    }
    return true;
}

static inline bool pectin_initialize(PectinRenderer *ctx, mach_port_t connection,
                                      const PectinGpuInfo *info) {
    *ctx = (PectinRenderer){ .conn = connection };
    if (!connection || info->ver != 71 || !info->iprev) return false;
    // Match Mesa's v3d_device_has_draw_index for the V3D 7.1 family.
    ctx->draw_index_record = info->iprev >= 10;
    const struct { PectinGpuBuffer *buffer; unsigned kib; } plan[] = {
        { &ctx->programs, 64 }, { &ctx->tiles, 2048 }, { &ctx->tile_state, 256 },
        { &ctx->binning, 1024 }, { &ctx->rendering, 256 }, { &ctx->indirect, 2048 }, { &ctx->vertices, 4096 },
    };
    for (unsigned i = 0; i < sizeof plan / sizeof plan[0]; i++)
        if (!pectin_allocate(connection, plan[i].buffer, plan[i].kib * 1024u)) return false;

    if (!pectin_upload_programs(ctx->programs)) return false;
    pectin_buffer_action(connection, PECTIN_SYNC_BUFFER, ctx->programs.handle);
    ctx->initialized = 1;
    return true;
}
