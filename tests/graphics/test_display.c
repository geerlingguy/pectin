#include <IOKit/IOKitLib.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../drivers/gpu/jobs.h"

static uint64_t info[] = {0, 100, 8, 448, 3584};
static uint64_t gpu[] = {42, 0x10000, 4096};
static unsigned reads, calls, change_at, words = 5;
static int map_status, gpu_status;
static size_t length = 4096;

// Like the kernel: a buffer has one mapping per process, and mapping it again returns that one.
enum { front, back, other_front, other_back, buffer_count };
static uint8_t buffers[buffer_count][4096];
static bool mapped[buffer_count];
static unsigned current[2] = {front, back};   // the buffer behind each memory type

static int query(unsigned method, uint64_t *output, unsigned *count) {
    if (method == PECTIN_FRAMEBUFFER_INFO) {
        assert(*count == 5);
        if (++reads == change_at) ++info[0];
        *count = words;
        memcpy(output, info, words * sizeof(uint64_t));
        return 0;
    }
    assert(method == PECTIN_FRAMEBUFFER_VA && *count == 3);
    memcpy(output, gpu, sizeof gpu);
    return gpu_status;
}

static int acquire(mach_port_t port, unsigned type, mach_vm_address_t *address, mach_vm_size_t *size) {
    assert(port == 72 && (type == PECTIN_FB_PRIMARY || type == PECTIN_FB_BACK));
    ++calls;
    if (map_status) return map_status;
    const unsigned buffer = current[type == PECTIN_FB_BACK];
    mapped[buffer] = true;
    *address = (uintptr_t)buffers[buffer];
    *size = length;
    return 0;
}

// Like the kernel: the type names the buffer whose mapping ends. The address is ignored.
static int release(unsigned type) {
    mapped[current[type == PECTIN_FB_BACK]] = false;
    return 0;
}

#define IOConnectCallScalarMethod(c, s, p, n, o, count) query(s, o, count)
#define IOConnectMapMemory64(c, h, task, a, sz, f) acquire(c, h, a, sz)
#define IOConnectUnmapMemory64(c, h, task, a) release(h)
#include "renderer/display.h"

static void check_mapped(const PectinDisplay *screen) {
    for (unsigned plane = 0; plane < 2; ++plane)
        for (unsigned i = 0; i < buffer_count; ++i)
            if (screen->cpu[plane] == buffers[i]) assert(mapped[i]);
}

static void change_mode(PectinDisplay *screen) {
    ++info[0];
    assert(pectin_refresh_display(screen, 72) == PectinDisplayReplaced);
    assert(screen->cpu[0] == buffers[current[0]] && !screen->cpu[1]);
    check_mapped(screen);
    pectin_display_back(screen, 72);
    assert(screen->cpu[1] == buffers[current[1]]);
    check_mapped(screen);
}

int main(void) {
    (void)release;
    PectinDisplay screen = {0};
    words = 4;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayRetry);
    words = 5;
    for (unsigned i = 1; i < 5; ++i) {
        const uint64_t saved = info[i];
        info[i] = 0;
        assert(pectin_refresh_display(&screen, 72) == PectinDisplayRetry);
        info[i] = 1ull << 32;
        assert(pectin_refresh_display(&screen, 72) == PectinDisplayRetry);
        info[i] = saved;
    }
    info[3] = 399;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayRetry);
    info[3] = 448;
    info[4] = 3583;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayRetry && !calls);
    info[4] = 3584;
    length = 3583;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayRetry && !screen.cpu[0]);
    length = 3584;
    map_status = -1;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayRetry && !screen.cpu[0]);
    map_status = 0;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayReplaced);
    assert(screen.cpu[0] == buffers[front] && screen.handle == 42 && screen.gpuVa == 0x10000);
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayCurrent && calls == 3);
    length = 3583;
    pectin_display_back(&screen, 72);
    assert(!screen.cpu[1]);
    length = 4096;
    pectin_display_back(&screen, 72);
    pectin_display_back(&screen, 72);
    assert(screen.cpu[1] == buffers[back] && calls == 5);
    check_mapped(&screen);

    // The mode changes again while a buffer is being mapped. The pair in use stays as it is.
    screen.flipState = 1;
    ++info[0];
    change_at = reads + 2;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayRetry);
    assert(screen.cpu[0] == buffers[front] && screen.cpu[1] == buffers[back] && screen.flipState == 1);
    check_mapped(&screen);
    gpu_status = -1;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayReplaced);
    assert(screen.cpu[0] == buffers[front] && !screen.cpu[1] && !screen.handle && !screen.gpuVa);
    assert(!screen.flipState);
    change_at = reads + 1;
    pectin_display_back(&screen, 72);
    assert(!screen.cpu[1]);
    check_mapped(&screen);
    gpu_status = 0;
    gpu[2] = 3583;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayReplaced && !screen.gpuVa);
    info[1] = 101;
    gpu[2] = 4096;
    assert(pectin_refresh_display(&screen, 72) == PectinDisplayReplaced);
    assert(screen.gpuVa && screen.mode.width == 101);

    // Kept buffers, a replaced pair, and back again. What is in use must never lose its mapping.
    for (unsigned i = 0; i < 4; ++i) change_mode(&screen);
    current[0] = other_front;
    for (unsigned i = 0; i < 3; ++i) change_mode(&screen);
    current[1] = other_back;
    for (unsigned i = 0; i < 3; ++i) change_mode(&screen);
    current[0] = front;
    current[1] = back;
    for (unsigned i = 0; i < 3; ++i) change_mode(&screen);
    puts("PASS display geometry, mode changes, partial mappings and mappings that stay in use");
}
