#pragma once
#include "vma2_kpi.hpp"

namespace pectin::storage {

// IOBlockStorageDevice reports for internal NVMe.
struct Media {
    const char *vendor, *product, *revision, *details;
    uint64_t blocks = 0;
    uint32_t sector = 0;
    bool attached = false, present = false, cache = false;
};

template<auto Describe, auto Flush>
struct BlockService {
    static uint32_t capacities(void *self, uint64_t *sizes, uint32_t count) noexcept {
        if (!sizes || !count) return 0;
        const auto disk = Describe(self);
        if (!disk.attached) return 0;
        sizes[0] = disk.blocks * disk.sector;
        return 1;
    }

    static IOReturn geometry(void *self, uint64_t *out, bool last) noexcept {
        if (!out) return kIOReturnBadArgument;
        const auto disk = Describe(self);
        if (!disk.attached || (last && !disk.blocks)) return kIOReturnBadArgument;
        *out = last ? disk.blocks - 1 : disk.sector;
        return kIOReturnSuccess;
    }

    static IOReturn state(void *self, bool *present, bool *changed) noexcept {
        if (present) *present = Describe(self).present;
        if (changed) *changed = false;
        return kIOReturnSuccess;
    }

    template<const char *Media::*Field>
    static const char *text(void *self) noexcept { return Describe(self).*Field; }

    template<bool Media::*Field>
    static IOReturn flag(void *self, bool *out) noexcept {
        if (out) *out = Describe(self).*Field;
        return kIOReturnSuccess;
    }

    static IOReturn block_size(void *self, uint64_t *out) noexcept { return geometry(self, out, false); }
    static IOReturn last_block(void *self, uint64_t *out) noexcept { return geometry(self, out, true); }
    static IOReturn eject(void *) noexcept { return kIOReturnUnsupported; }
    static IOReturn format(void *, uint64_t) noexcept { return kIOReturnUnsupported; }
    static IOReturn acknowledge(void *, bool) noexcept { return kIOReturnSuccess; }
    static IOReturn poll(void *, bool *required, bool *expensive) noexcept {
        if (required) *required = false;
        if (expensive) *expensive = false;
        return kIOReturnSuccess;
    }
    static IOReturn disabled(void *self, bool *out) noexcept { return poll(self, out, nullptr); }
    static IOReturn sync(void *self, uint64_t, uint64_t, uint32_t) noexcept { return Flush(self); }

    static void install(uint64_t *slots) noexcept {
        using namespace kpi;
        set_vslot(slots, kSlotBlkGetVendorString, text<&Media::vendor>);
        set_vslot(slots, kSlotBlkGetProductString, text<&Media::product>);
        set_vslot(slots, kSlotBlkGetRevisionString, text<&Media::revision>);
        set_vslot(slots, kSlotBlkGetAdditionalInfo, text<&Media::details>);
        set_vslot(slots, kSlotBlkDoGetFormatCapacities, capacities);
        set_vslot(slots, kSlotBlkReportBlockSize, block_size);
        set_vslot(slots, kSlotBlkReportMaxValidBlock, last_block);
        set_vslot(slots, kSlotBlkReportMediaState, state);
        set_vslot(slots, kSlotBlkReportPollRequirements, poll);
        set_vslot(slots, kSlotBlkReportEjectability, disabled);
        set_vslot(slots, kSlotBlkReportRemovability, disabled);
        set_vslot(slots, kSlotBlkReportLockability, disabled);
        set_vslot(slots, kSlotBlkReportWriteProtection, disabled);
        set_vslot(slots, kSlotBlkGetWriteCacheState, flag<&Media::cache>);
        set_vslot(slots, kSlotBlkSetWriteCacheState, acknowledge);
        set_vslot(slots, kSlotBlkDoEjectMedia, eject);
        set_vslot(slots, kSlotBlkDoFormatMedia, format);
        set_vslot(slots, kSlotBlkDoLockUnlockMedia, acknowledge);
        set_vslot(slots, kSlotBlkDoSynchronizeCache, Flush);
        set_vslot(slots, kSlotBlkDoSynchronize, sync);
    }
};

} // namespace pectin::storage
