/* Raw sector access for the startup keystore on a disk that Apple's own drivers manage, such as
 * a USB drive under AppleUSBXHCIPCI and IOUSBMassStorageDriver. Requests go to the
 * IOBlockStorageDriver through IOStorage's synchronous read and write, below IOMedia, so they
 * need no open of the keystore partition and leave the mounted volumes alone. */
#include "apple_block_raw.hpp"

#include "platform.hpp"

namespace pectin::apple_block {
namespace {

using storage::RawDiskRef;

constexpr uint32_t kMagic = 0x41424c4bu;  // 'ABLK'
constexpr uint32_t kMaxHops = 16u;
// Bounce buffer per request; a keystore slot is written in a few chunks.
constexpr uint64_t kChunkBytes = 256u * 1024u;

struct Disk {
    IORegistryEntry *driver;
    uint32_t generation;
    uint32_t block_size;
    uint64_t total_blocks;
};

constinit Disk g_disk{};
constinit uint32_t g_generation = 0u;

void release(const void *object) noexcept {
    if (object) kpi_OSObject_release(static_cast<const OSObject *>(object));
}

bool number(const IORegistryEntry *entry, const char *key, uint64_t &out) noexcept {
    OSObject *property = kpi_IORegistryEntry_copyProperty(entry, key);
    void *value = property ? kpi_OSMetaClassBase_metaCast(property, "OSNumber") : nullptr;
    if (value) out = kpi_OSNumber_unsigned64BitValue(value);
    release(property);
    return value != nullptr;
}

// The USB device that ultimately provides the driver, or none.
bool usb_identity(const IORegistryEntry *driver, uint16_t &vid, uint16_t &pid) noexcept {
    const IORegistryEntry *entry = driver;
    IORegistryEntry *held = nullptr;
    bool found = false;
    for (uint32_t hop = 0; hop < kMaxHops && entry; ++hop) {
        IORegistryEntry *parent = kpi_IORegistryEntry_copyParentEntry(entry, kpi_gIOServicePlane);
        release(held);
        held = parent;
        entry = parent;
        if (parent && kpi_OSMetaClassBase_metaCast(parent, "IOUSBHostDevice")) {
            uint64_t v = 0, p = 0;
            found = number(parent, "idVendor", v) && number(parent, "idProduct", p);
            vid = static_cast<uint16_t>(v);
            pid = static_cast<uint16_t>(p);
            break;
        }
    }
    release(held);
    return found;
}

bool live(const RawDiskRef &ref) noexcept {
    return ref.index == kMagic && g_disk.driver && ref.attach_gen == g_disk.generation &&
           !kpi_IOService_isInactive(g_disk.driver);
}

bool transfer(const RawDiskRef &ref, uint64_t lba, uint32_t nblks, uint8_t *in, const uint8_t *out) noexcept {
    if (!nblks || !live(ref) || lba >= g_disk.total_blocks || nblks > g_disk.total_blocks - lba) return false;
    const uint64_t bs = g_disk.block_size;
    const uint64_t total = nblks * bs;
    const IODirection direction = in ? kIODirectionIn : kIODirectionOut;
    for (uint64_t done = 0; done < total;) {
        const uint64_t bytes = total - done < kChunkBytes ? total - done : kChunkBytes;
        auto *buffer = kpi_IOBufferMemoryDescriptor_withOptions(direction, bytes, 4096u);
        if (!buffer) return false;
        auto *memory = reinterpret_cast<IOMemoryDescriptor *>(buffer);
        auto *bytes_va = static_cast<uint8_t *>(kpi_IOBufferMemoryDescriptor_getBytesNoCopy(buffer));
        bool ok = bytes_va && kpi_IOGeneralMemoryDescriptor_prepare(memory, direction) == kIOReturnSuccess;
        if (ok) {
            if (out) mem_copy(bytes_va, out + done, bytes);
            uint64_t actual = 0;
            const uint64_t offset = lba * bs + done;
            const IOReturn status = in
                ? kpi_IOStorage_read(g_disk.driver, g_disk.driver, offset, memory, nullptr, &actual)
                : kpi_IOStorage_write(g_disk.driver, g_disk.driver, offset, memory, nullptr, &actual);
            ok = status == kIOReturnSuccess && actual == bytes;
            if (ok && in) mem_copy(in + done, bytes_va, bytes);
            kpi_IOGeneralMemoryDescriptor_complete(memory, direction);
        }
        release(buffer);
        if (!ok) return false;
        done += bytes;
    }
    return true;
}

}  // namespace

bool raw_disk_for_driver(IORegistryEntry *driver, const IORegistryEntry *whole, RawDiskRef &ref) noexcept {
    if (!driver || !whole || !kpi_OSMetaClassBase_metaCast(driver, "IOBlockStorageDriver")) return false;
    uint16_t vid = 0, pid = 0;
    uint64_t block_size = 0, size = 0;
    if (!usb_identity(driver, vid, pid) || !number(whole, "Preferred Block Size", block_size) ||
        !number(whole, "Size", size) || (block_size != 512u && block_size != 4096u) || size < 3u * block_size)
        return false;
    kpi_OSObject_retain(reinterpret_cast<OSObject *>(driver));
    release(g_disk.driver);
    g_disk = {driver, ++g_generation, static_cast<uint32_t>(block_size), size / block_size};
    ref = {kMagic, g_disk.generation, g_disk.block_size, g_disk.total_blocks, vid, pid};
    return true;
}

bool raw_read(const RawDiskRef &ref, uint64_t lba, uint32_t nblks, void *buf) noexcept {
    return buf && transfer(ref, lba, nblks, static_cast<uint8_t *>(buf), nullptr);
}

bool raw_write(const RawDiskRef &ref, uint64_t lba, uint32_t nblks, const void *buf) noexcept {
    return buf && transfer(ref, lba, nblks, nullptr, static_cast<const uint8_t *>(buf));
}

bool raw_sync_cache(const RawDiskRef &ref) noexcept {
    return live(ref) && kpi_IOBlockStorageDriver_synchronize(g_disk.driver, g_disk.driver, 0u, 0u, 0u) ==
                            kIOReturnSuccess;
}

}  // namespace pectin::apple_block
