// IONVRAMController with the banks of BOOT/nvram.bin. macOS has read its variables from the copy in
// nvram-proxy-data by the time this starts, and only writes here.
#include "nvram_controller.hpp"
#include "fat32_file.hpp"
#include "platform.hpp"

namespace pectin::nvram {
namespace {

static_assert(in_bank(0, 0x4000, 0x4000) && in_bank(0x3fff, 1, 0x4000));
static_assert(!in_bank(0, 0, 0x4000) && !in_bank(0x4000, 1, 0x4000) && !in_bank(1, ~0ull, 0x4000));

constexpr char name[] = "PectinNVRAM";
constexpr uint32_t object_bytes = 512;
CustomMetaClass metadata{};
IOService *service{};
IOLock *lock{};

enum class File : uint8_t { none, open, failed };
// Under the lock. `stored` is what the file holds, `banks` what macOS wrote. They differ until the drive is open.
File state{};
uint8_t *banks{};
uint8_t *stored{};
uint32_t selected{};
storage::StartupDisk disk{};
storage::Fat32File<kFileBytes> file{};

bool same(const uint8_t *a, const uint8_t *b, uint32_t bytes) noexcept {
    for (uint32_t i = 0; i < bytes; ++i) if (a[i] != b[i]) return false;
    return true;
}

IOReturn fail(const char *why) noexcept {
    state = File::failed;
    klog("[pectin:nvram] ERROR: %s. NVRAM is no longer saved until the next restart\n", why);
    return kIOReturnIOError;
}

// The volume may be mounted, and somebody may have replaced the file since. Its blocks could belong to another
// file by now, so only write over what this driver left there.
IOReturn store(uint32_t bank) noexcept {
    const uint32_t offset = bank * kBankBytes;
    auto *found = static_cast<uint8_t *>(kpi_IOMallocData(kBankBytes));
    if (!found) return kIOReturnNoMemory;
    const bool readable = file.read(disk, offset, found, kBankBytes);
    const bool ours = readable && same(found, stored + offset, kBankBytes);
    kpi_IOFreeData(found, kBankBytes);
    if (!readable) return fail("could not read nvram.bin");
    if (!ours) return fail("nvram.bin was changed or replaced");
    if (!file.write(disk, offset, banks + offset, kBankBytes) || !disk.sync(disk)) return fail("could not write nvram.bin");
    mem_copy(stored + offset, banks + offset, kBankBytes);
    return kIOReturnSuccess;
}

IOReturn select(void *, uint32_t bank) noexcept {
    if (bank >= kBanks) return kIOReturnBadArgument;
    platform::ScopedIoLock guard(lock);
    selected = bank;
    return kIOReturnSuccess;
}

// macOS writes the whole bank right after. Until then the old one is better than none.
IOReturn erase(void *) noexcept { return kIOReturnSuccess; }

IOReturn read(void *, uint64_t offset, uint8_t *buffer, uint64_t length) noexcept {
    if (!buffer || !in_bank(offset, length, kBankBytes)) return kIOReturnBadArgument;
    platform::ScopedIoLock guard(lock);
    mem_copy(buffer, banks + selected * kBankBytes + offset, length);
    return kIOReturnSuccess;
}

// Saves right away, because macOS ignores errors from sync().
IOReturn write(void *, uint64_t offset, uint8_t *buffer, uint64_t length) noexcept {
    if (!buffer || !in_bank(offset, length, kBankBytes)) return kIOReturnBadArgument;
    platform::ScopedIoLock guard(lock);
    mem_copy(banks + selected * kBankBytes + offset, buffer, length);
    if (state == File::open) return store(selected);
    return state == File::failed ? kIOReturnIOError : kIOReturnSuccess;
}

const char *load_banks() noexcept {
    IORegistryEntry *chosen = kpi_IOBSDRegistryEntryForDeviceTree("/chosen");
    if (!chosen) return "IODeviceTree:/chosen not found";
    const char *why = nullptr;
    auto *prop = kpi_IORegistryEntry_copyProperty(chosen, "pectin-nvram-banks");
    const auto *data = prop && kpi_OSMetaClassBase_metaCast(prop, "OSData")
                           ? reinterpret_cast<const OSData *>(prop) : nullptr;
    if (!data || kpi_OSData_getLength(data) != kFileBytes) {
        why = "/chosen pectin-nvram-banks is missing or has the wrong size";
    } else {
        banks = static_cast<uint8_t *>(kpi_IOMallocData(kFileBytes));
        stored = static_cast<uint8_t *>(kpi_IOMallocData(kFileBytes));
        if (!banks || !stored) {
            why = "out of memory";
        } else {
            mem_copy(banks, kpi_OSData_getBytesNoCopy(data), kFileBytes);
            mem_copy(stored, banks, kFileBytes);
        }
    }
    if (prop) kpi_OSObject_release(prop);
    // Any program can read the device tree, but not every variable. macOS removes nvram-proxy-data as well.
    kpi_IORegistryEntry_removeProperty(chosen, "pectin-nvram-banks");
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(chosen));
    return why;
}

// Stage 1 blanked a bank that wasn't intact.
bool handed_over(const uint8_t *found) noexcept {
    for (uint32_t i = 0; i < kBanks; ++i) {
        const uint8_t *ours = stored + i * kBankBytes, *theirs = found + i * kBankBytes;
        if (valid(theirs) ? !same(ours, theirs, kBankBytes) : valid(ours)) return false;
    }
    return true;
}

IOService *attach_controller(IOService *provider) noexcept {
    void *module = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    const auto ok = metadata.init(name, &kpi_gMetaClass_IONVRAMController, object_bytes,
                                  [](const OSMetaClass *) -> OSObject * { return nullptr; });
    if (module) kpi_OSMetaClass_postModLoad(module);
    if (!ok) return nullptr;

    auto *methods = clone_vtable(kpi_vtable_IONVRAMController, kpi::kVtableSlotsIONVRAMController);
    if (!methods) return nullptr;
    auto no_destroy = +[](void *) noexcept {};
    set_vslot(methods, kpi::kSlotDtorD0, no_destroy);
    set_vslot(methods, kpi::kSlotDtorD1, no_destroy);
    set_vslot(methods, kpi::kSlotGetMetaClass, +[](const void *) noexcept -> const OSMetaClass * {
        return metadata.as_meta();
    });
    set_vslot(methods, kpi::kSlotNvramSelect, select);
    set_vslot(methods, kpi::kSlotNvramEraseBank, erase);
    set_vslot(methods, kpi::kSlotNvramRead, read);
    set_vslot(methods, kpi::kSlotNvramWrite, write);

    auto *instance = static_cast<IOService *>(kpi_IOMallocData(object_bytes));
    if (!instance) return nullptr;
    mem_zero(instance, object_bytes);
    kpi_IONVRAMController_ctor(instance, metadata.as_meta());
    install_vptr(instance, methods);
    kpi_OSMetaClass_instanceConstructed(metadata.as_meta());
    if (kpi_IOService_init(instance, nullptr) && kpi_IOService_attach(instance, provider))
        return instance;
    kpi_IOFreeData(instance, object_bytes);
    return nullptr;
}

} // namespace

// IONVRAMController::registerService hands the controller to IODTNVRAM and
// then publishes IONVRAM. It reads the header of each bank on the way.
bool register_controller() noexcept {
    if (service) return true;
    if (const char *why = load_banks()) {
        klog("[pectin:nvram] no controller: %s\n", why);
        return false;
    }
    auto *resources = kpi_IOService_getResourceService();
    if (!resources || !(lock = kpi_IOLockAlloc())) return false;
    auto *instance = attach_controller(resources);
    if (!instance) {
        klog("[pectin:nvram] no controller: could not create it\n");
        return false;
    }
    kpi_IORegistryEntry_setName(instance, name, nullptr);
    kpi_IORegistryEntry_setPropStr(instance, "IOClass", name);
    kpi_IOService_start(instance, resources);
    service = instance;
    kpi_IONVRAMController_registerService(instance, 0);
    return true;
}

bool open_file(const storage::StartupDisk &on, uint64_t first, uint64_t blocks) noexcept {
    if (!service) return false;
    auto *found = static_cast<uint8_t *>(kpi_IOMallocData(kFileBytes));
    if (!found) return false;
    storage::Fat32File<kFileBytes> here{};
    platform::ScopedIoLock guard(lock);
    const bool ok = state == File::none && here.find(on, first, blocks, "NVRAM   BIN", found) &&
                    here.read(on, 0, found, kFileBytes) && handed_over(found);
    if (ok) {
        disk = on;
        file = here;
        mem_copy(stored, found, kFileBytes);
        state = File::open;
        klog("[pectin:nvram] saving to nvram.bin on %s\n", disk.name);
        // Whatever macOS saved before the drive was there.
        for (uint32_t i = 0; i < kBanks && state == File::open; ++i) {
            const uint32_t offset = i * kBankBytes;
            if (valid(banks + offset) && !same(banks + offset, stored + offset, kBankBytes)) (void)store(i);
        }
    }
    kpi_IOFreeData(found, kFileBytes);
    return ok;
}

void no_file() noexcept {
    klog("[pectin:nvram] the startup drive has no BOOT/nvram.bin that was loaded at startup. NVRAM isn't saved\n");
}

} // namespace pectin::nvram
