// SPDX-License-Identifier: MIT
#pragma once

#include "vma2_kpi.hpp"
#include "io_sync.hpp"

namespace pectin::display {

// Value-initialize with {}. The descriptor owns the only CPU mapping.
// Stop scanout before release() and never copy live storage.
// clear() may run during scanout. The screen then turns black early.
struct ScanoutStorage {
    IOBufferMemoryDescriptor *desc;
    uint64_t phys;
    uintptr_t pixels;
    size_t size_bytes;

    bool alloc(size_t bytes, size_t alignment) noexcept {
        constexpr size_t max_bytes = 36 * 1024 * 1024;
        constexpr size_t page_mask = kHostPageSize - 1;
        if (desc || !bytes || bytes > max_bytes ||
            !alignment || (alignment & (alignment - 1))) {
            return false;
        }

        constexpr IOOptionBits contiguous = 0x10;   // kIOMemoryPhysicallyContiguous
        constexpr IOOptionBits write_combine = 0x400; // kIOMapWriteCombineCache
        const size_t capacity = (bytes + page_mask) & ~page_mask;
        auto *buffer = kpi_IOBufferMemoryDescriptor_withOptions(
            kIODirectionInOut | contiguous | write_combine, capacity, alignment);
        if (!buffer) {
            return false;
        }

        auto *memory = reinterpret_cast<IOMemoryDescriptor *>(buffer);
        if (kpi_IOGeneralMemoryDescriptor_prepare(memory, kIODirectionInOut) != kIOReturnSuccess) {
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(buffer));
            return false;
        }

        // Every prepared descriptor needs complete(), including on failure.
        desc = buffer;
        IOByteCount length = 0;
        const uint64_t address = kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(
            memory, 0, &length, 0);
        if (!address || length < capacity || (address & (alignment - 1))) {
            release();
            return false;
        }

        void *base = kpi_IOBufferMemoryDescriptor_getBytesNoCopy(desc);
        if (!base) {
            release();
            return false;
        }
        mem_zero(base, capacity);
        platform::dsb_sy();
        phys = address;
        pixels = reinterpret_cast<uintptr_t>(base);
        size_bytes = capacity;
        return true;
    }

    void release() noexcept {
        if (desc) {
            kpi_IOGeneralMemoryDescriptor_complete(
                reinterpret_cast<IOMemoryDescriptor *>(desc), kIODirectionInOut);
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(desc));
            *this = {};
        }
    }

    bool valid() const noexcept {
        return desc && phys && pixels && size_bytes;
    }

    bool fits(size_t bytes) const noexcept { return valid() && bytes && bytes <= size_bytes; }

    void clear(size_t bytes) const noexcept {
        if (!fits(bytes)) return;
        mem_zero(reinterpret_cast<void *>(pixels), bytes);
        platform::dsb_sy();
    }
};

} // namespace pectin::display
