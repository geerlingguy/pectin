#pragma once
/* BCM2712 SDHCI v3.0 (microSD) IOBlockStorageDevice driver for macOS 27.2.1. */

#include "raw_disk.hpp"

namespace pectin::sdhci {

// Raw I/O is restricted to the active startup card.
bool raw_disk_for_provider(const IORegistryEntry *, storage::RawDiskRef &) noexcept;
bool raw_read(const storage::RawDiskRef &, uint64_t, uint32_t, void *) noexcept;
bool raw_write(const storage::RawDiskRef &, uint64_t, uint32_t, const void *) noexcept;
bool raw_sync_cache(const storage::RawDiskRef &) noexcept;

bool register_service() noexcept;
bool is_online() noexcept;
/* Called once IOFindBSDRoot has resolved the root device: publishes any boot-time data card
 * that was held back so the boot disk keeps disk0, and starts the SD_CDET_N hot-plug monitor. */
void root_device_resolved() noexcept;

}  // namespace pectin::sdhci
