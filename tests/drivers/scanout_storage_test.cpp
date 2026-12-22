// SPDX-License-Identifier: MIT
#include "scanout_storage.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

using pectin::display::ScanoutStorage;
static_assert(std::is_standard_layout_v<ScanoutStorage>);
static_assert(std::is_trivial_v<ScanoutStorage>);

namespace {
constexpr size_t limit = 36 * 1024 * 1024;
constexpr size_t alignment = 65536;
constexpr uint64_t physical = 0x123450000ULL;
enum class Failure { none, allocation, prepare, no_segment, short_segment, misaligned, no_mapping };
struct Mock {
    Failure failure{};
    pectin::IOBufferMemoryDescriptor desc;
    std::vector<uint8_t> bytes;
    std::string calls;
    size_t zeroed{};
} mock;

void check_empty(const ScanoutStorage &storage) {
    assert(!storage.valid());
    assert(!storage.desc && !storage.phys && !storage.pixels && !storage.size_bytes);
}
} // namespace

namespace pectin {
IOBufferMemoryDescriptor *kpi_IOBufferMemoryDescriptor_withOptions(
    IOOptionBits flags, size_t capacity, size_t requested_alignment) {
    mock.calls += "alloc ";
    assert(flags == 0x413);
    assert(requested_alignment == alignment);
    if (mock.failure == Failure::allocation) return nullptr;
    mock.bytes.assign(capacity, 0x7f);
    mock.zeroed = capacity;
    return &mock.desc;
}

int kpi_IOGeneralMemoryDescriptor_prepare(IOMemoryDescriptor *md, IOOptionBits direction) {
    assert(md == reinterpret_cast<IOMemoryDescriptor *>(&mock.desc));
    assert(direction == kIODirectionInOut);
    mock.calls += "prepare ";
    return mock.failure == Failure::prepare ? -1 : kIOReturnSuccess;
}

uint64_t kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(
    IOMemoryDescriptor *md, IOByteCount offset, IOByteCount *length, IOOptionBits options) {
    assert(md == reinterpret_cast<IOMemoryDescriptor *>(&mock.desc));
    assert(!offset && !options);
    mock.calls += "segment ";
    *length = mock.bytes.size() - (mock.failure == Failure::short_segment ? 1u : 0u);
    if (mock.failure == Failure::no_segment) return 0;
    if (mock.failure == Failure::misaligned) return physical + kHostPageSize;
    return physical;
}

void *kpi_IOBufferMemoryDescriptor_getBytesNoCopy(IOBufferMemoryDescriptor *desc) {
    assert(desc == &mock.desc);
    mock.calls += "mapping ";
    return mock.failure == Failure::no_mapping ? nullptr : mock.bytes.data();
}

void mem_zero(void *address, size_t count) {
    assert(address == mock.bytes.data() && count == mock.zeroed);
    mock.calls += "zero ";
    std::memset(address, 0, count);
}

void platform::dsb_sy() {
    const auto end = mock.bytes.begin() + static_cast<std::ptrdiff_t>(mock.zeroed);
    assert(std::all_of(mock.bytes.begin(), end, [](auto byte) { return !byte; }));
    mock.calls += "barrier ";
}

int kpi_IOGeneralMemoryDescriptor_complete(IOMemoryDescriptor *md, IOOptionBits direction) {
    assert(md == reinterpret_cast<IOMemoryDescriptor *>(&mock.desc));
    assert(direction == kIODirectionInOut);
    mock.calls += "complete ";
    return kIOReturnSuccess;
}

void kpi_OSObject_release(const OSObject *desc) {
    assert(desc == reinterpret_cast<const OSObject *>(&mock.desc));
    mock.calls += "release ";
}
} // namespace pectin

int main() {
    ScanoutStorage storage{};
    check_empty(storage);
    storage.release();
    assert(!storage.alloc(0, alignment));
    assert(!storage.alloc(limit + 1, alignment));
    assert(!storage.alloc(SIZE_MAX, alignment));
    assert(!storage.alloc(1, 0));
    assert(!storage.alloc(1, 3));
    check_empty(storage);
    assert(mock.calls.empty());

    auto check_failure = [&](Failure reason, const char *calls) {
        mock.calls.clear();
        mock.failure = reason;
        assert(!storage.alloc(1, alignment));
        check_empty(storage);
        storage.release();
        assert(mock.calls == calls);
    };
    check_failure(Failure::allocation, "alloc ");
    check_failure(Failure::prepare, "alloc prepare release ");
    check_failure(Failure::no_segment, "alloc prepare segment complete release ");
    check_failure(Failure::short_segment, "alloc prepare segment complete release ");
    check_failure(Failure::misaligned, "alloc prepare segment complete release ");
    check_failure(Failure::no_mapping, "alloc prepare segment mapping complete release ");

    auto check_success = [&](size_t request, size_t capacity) {
        mock.calls.clear();
        mock.failure = Failure::none;
        assert(storage.alloc(request, alignment));
        assert(storage.valid());
        assert(mock.calls == "alloc prepare segment mapping zero barrier ");
        assert(mock.bytes.size() == capacity);
        mock.bytes.front() = 0xac;
        assert(!storage.alloc(1, alignment));
        assert(storage.desc == &mock.desc && storage.phys == physical);
        assert(storage.pixels == reinterpret_cast<uintptr_t>(mock.bytes.data()));
        assert(storage.size_bytes == capacity && mock.bytes.front() == 0xac);
        storage.release();
        check_empty(storage);
        storage.release();
        assert(mock.calls == "alloc prepare segment mapping zero barrier complete release ");
    };
    check_success(1, 16384);
    check_success(16384, 16384);
    check_success(16385, 32768);
    check_success(limit, limit);

    // The startup reservation holds every picture up to 4096x2160 and is only
    // blanked, never moved, when a mode changes.
    constexpr size_t largest = 4096u * 2160u * 4u;
    mock.failure = Failure::none;
    assert(!storage.fits(1));
    storage.clear(1);
    assert(storage.alloc(largest, alignment));
    const auto reserved = storage;
    for (const size_t bytes : {size_t{2560u * 1080u * 4u}, size_t{3840u * 2160u * 4u}, largest,
                               size_t{1920u * 1080u * 4u}}) {
        assert(storage.fits(bytes));
        std::fill(mock.bytes.begin(), mock.bytes.end(), uint8_t{0x7f});
        mock.calls.clear();
        mock.zeroed = bytes;
        storage.clear(bytes);
        assert(mock.calls == "zero barrier ");
        assert(bytes == mock.bytes.size() || mock.bytes[bytes] == 0x7f);
        assert(storage.desc == reserved.desc && storage.phys == reserved.phys &&
               storage.pixels == reserved.pixels && storage.size_bytes == reserved.size_bytes);
    }
    mock.calls.clear();
    assert(!storage.fits(0) && !storage.fits(storage.size_bytes + 1));
    storage.clear(0);
    storage.clear(storage.size_bytes + 1);
    assert(mock.calls.empty());
    storage.release();
}
