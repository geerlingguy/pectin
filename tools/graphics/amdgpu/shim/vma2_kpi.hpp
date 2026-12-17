#pragma once
// User-space stand-ins for the kext services drivers/pci/atom_bios.cpp uses,
// so the same interpreter source runs in pectin-amdgpu.
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <time.h>
#include <unistd.h>

extern bool g_atom_trace;

namespace pectin {
template <typename... Args>
inline void klog(const char *fmt, Args... args) noexcept {
    // One line per command table only with -v; problems always print.
    if (!g_atom_trace && strstr(fmt, " table 0x%02x @")) return;
    fprintf(stderr, fmt, args...);
}
inline void mem_zero(void *dst, size_t len) noexcept { memset(dst, 0, len); }
inline uint64_t now_usec() noexcept {
#ifdef __APPLE__
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000ULL;
#else
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec) * 1000000ULL + uint64_t(t.tv_nsec) / 1000ULL;
#endif
}
inline void udelay(uint32_t us) noexcept {
    const uint64_t end = now_usec() + us;
    if (us >= 2000) usleep(us - 1000);
    while (now_usec() < end) {
    }
}
} // namespace pectin

inline void *kpi_IOMallocData(size_t size) { return malloc(size); }
inline void kpi_IOFreeData(void *p, size_t) { free(p); }
