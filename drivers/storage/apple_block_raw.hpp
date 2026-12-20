#pragma once
// Raw keystore access to a startup disk driven by Apple's storage stack.

#include "raw_disk.hpp"

namespace pectin::apple_block {

// Accept only an IOBlockStorageDriver below an IOUSBHostDevice. `whole`
// is the driver's whole-disk IOMedia, which reports the geometry.
bool raw_disk_for_driver(IORegistryEntry *driver, const IORegistryEntry *whole,
                         storage::RawDiskRef &ref) noexcept;
bool raw_read(const storage::RawDiskRef &ref, uint64_t lba, uint32_t nblks, void *buf) noexcept;
bool raw_write(const storage::RawDiskRef &ref, uint64_t lba, uint32_t nblks, const void *buf) noexcept;
bool raw_sync_cache(const storage::RawDiskRef &ref) noexcept;

}  // namespace pectin::apple_block
