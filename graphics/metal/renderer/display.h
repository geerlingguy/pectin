#pragma once
#include "context.h"

typedef struct {
    uint64_t generation;
    uint32_t width, height, pitch, size;
} PectinDisplayMode;

typedef struct {
    PectinDisplayMode mode;
    uint8_t *cpu[2];
    uint32_t handle, gpuVa;
    int flipState;  // 0 before negotiation, 1 while flipping, -1 for a single buffer
    double nextCheck;
} PectinDisplay;

static inline bool pectin_display_mode(mach_port_t connection, PectinDisplayMode *mode) {
    uint64_t info[5] = {0};
    uint32_t count = 5;
    if (IOConnectCallScalarMethod(connection, PECTIN_FRAMEBUFFER_INFO, NULL, 0,
                                  info, &count) != KERN_SUCCESS || count != 5) return false;
    for (unsigned i = 1; i < 5; ++i)
        if (!info[i] || info[i] > UINT32_MAX) return false;
    // The scanout target holds one BGRA8 word per pixel, possibly with row padding.
    if (info[3] < 4 * info[1] || info[4] < info[3] * info[2]) return false;
    *mode = (PectinDisplayMode){info[0], info[1], info[2], info[3], info[4]};
    return true;
}

static inline bool pectin_same_mode(PectinDisplayMode a, PectinDisplayMode b) {
    return a.generation == b.generation && a.width == b.width && a.height == b.height &&
           a.pitch == b.pitch && a.size == b.size;
}

// The driver keeps its buffers when the mode changes, and mapping a buffer again returns the mapping
// it already has. The kernel finds a mapping to end by memory type and ignores the address, so an unmap
// here would end the one in use. Every buffer therefore stays mapped, also for presenters that still
// write to the previous pair. At most one mapping exists for each buffer.
//
// The display can change between the metadata query and a CPU or GPU map.
// Publish only mappings bracketed by matching snapshots.
static inline uint8_t *pectin_map_plane(mach_port_t connection, unsigned plane, PectinDisplayMode mode) {
    mach_vm_address_t address = 0;
    mach_vm_size_t size = 0;
    const int status = IOConnectMapMemory64(connection, plane ? PECTIN_FB_BACK : PECTIN_FB_PRIMARY,
                                             mach_task_self(), &address, &size, kIOMapAnywhere);
    uint8_t *cpu = (uint8_t *)(uintptr_t)address;
    return status == KERN_SUCCESS && size >= (uint64_t)mode.pitch * mode.height ? cpu : NULL;
}

static inline void pectin_display_back(PectinDisplay *display, mach_port_t connection) {
    if (display->cpu[1] || !display->cpu[0]) return;
    uint8_t *back = pectin_map_plane(connection, 1, display->mode);
    if (!back) return;
    PectinDisplayMode observed;
    if (pectin_display_mode(connection, &observed) && pectin_same_mode(observed, display->mode))
        display->cpu[1] = back;
}

typedef enum { PectinDisplayRetry, PectinDisplayCurrent, PectinDisplayReplaced } PectinDisplayChange;

static inline PectinDisplayChange pectin_refresh_display(PectinDisplay *display, mach_port_t connection) {
    PectinDisplayMode next, observed;
    if (!pectin_display_mode(connection, &next)) return PectinDisplayRetry;
    if (display->cpu[0] && pectin_same_mode(display->mode, next)) return PectinDisplayCurrent;
    uint8_t *cpu = pectin_map_plane(connection, 0, next);
    if (!cpu) return PectinDisplayRetry;

    uint64_t gpu[3] = {0};
    uint32_t count = 3;
    const bool mapped = IOConnectCallScalarMethod(connection, PECTIN_FRAMEBUFFER_VA, NULL, 0,
                                                  gpu, &count) == KERN_SUCCESS && count == 3 &&
                        gpu[0] && gpu[0] <= UINT32_MAX && gpu[1] && gpu[1] <= UINT32_MAX &&
                        gpu[2] >= (uint64_t)next.pitch * next.height;
    if (!pectin_display_mode(connection, &observed) || !pectin_same_mode(observed, next))
        return PectinDisplayRetry;

    display->cpu[0] = cpu;
    display->cpu[1] = NULL;
    display->mode = next;
    display->flipState = 0;
    display->handle = mapped ? (uint32_t)gpu[0] : 0;
    display->gpuVa = mapped ? (uint32_t)gpu[1] : 0;
    return PectinDisplayReplaced;
}
