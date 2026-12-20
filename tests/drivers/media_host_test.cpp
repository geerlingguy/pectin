#include "media.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace pectin;
using namespace pectin::storage;

static Media describe(void *self) { return *static_cast<Media *>(self); }
static IOReturn flush(void *self) noexcept {
    return describe(self).present ? kIOReturnSuccess : kIOReturnNotReady;
}

static void check(Media media) {
    using Service = BlockService<describe, flush>;
    uint64_t table[kpi::kVtableSlotsIOBlockStorageDevice]{};
    Service::install(table);
    unsigned count = 0;
    for (auto entry : table) count += entry != 0;
    assert(count == 20 && !table[kpi::kSlotBlkDoAsyncReadWrite]);
    using Query = IOReturn (*)(void *, bool *) noexcept;
    using Text = const char *(*)(void *) noexcept;
    const auto vendor = reinterpret_cast<Text>(table[kpi::kSlotBlkGetVendorString]);
    assert(!strcmp(vendor(&media), media.vendor));
    for (unsigned i = 0; i < 16; ++i) {
        media.attached = i & 1;
        media.present = media.attached && (i & 2);
        media.cache = i & 4;
        media.blocks = (i & 8) ? 0x100000001ull : 0;
        uint64_t number = 42;
        assert(Service::capacities(&media, nullptr, 1) == 0);
        assert(Service::capacities(&media, &number, 0) == 0 && number == 42);
        assert(Service::capacities(&media, &number, 1) == media.attached);
        assert(number == (media.attached ? media.sector * media.blocks : 42));
        assert(Service::block_size(&media, nullptr) == kIOReturnBadArgument);
        assert(Service::block_size(&media, &number) == (media.attached ? kIOReturnSuccess : kIOReturnBadArgument));
        assert(number == (media.attached ? media.sector : 42));
        bool valid = media.attached && media.blocks;
        assert(Service::last_block(&media, &number) == (valid ? kIOReturnSuccess : kIOReturnBadArgument));
        if (valid) assert(number == 0x100000000ull);
        bool present = true, changed = true;
        assert(!Service::state(&media, &present, &changed) && present == media.present && !changed);
        assert(!Service::state(&media, nullptr, nullptr));
        assert(Service::eject(&media) == kIOReturnUnsupported);
        assert(Service::format(&media, 1) == kIOReturnUnsupported);
        assert(Service::sync(&media, 0, 0, 0) == flush(&media));
        const struct { unsigned key; bool value; } flags[] = {
            {kpi::kSlotBlkReportEjectability, false},
            {kpi::kSlotBlkReportRemovability, false},
            {kpi::kSlotBlkGetWriteCacheState, media.cache},
            {kpi::kSlotBlkReportLockability, false},
            {kpi::kSlotBlkReportWriteProtection, false},
        };
        for (auto flag : flags) {
            auto get = reinterpret_cast<Query>(table[flag.key]);
            bool value = !flag.value;
            assert(!get(&media, &value) && value == flag.value);
            assert(!get(&media, nullptr));
        }
    }
}

int main() {
    check({"NVMe", "SSD", "1.4", "Internal", 0, 4096});
    puts("PASS block service capacity, detach, flags, cache and geometry through the kernel interface");
}
