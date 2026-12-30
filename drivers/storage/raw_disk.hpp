#pragma once
#include <stdint.h>

namespace pectin {
struct IORegistryEntry;
}

namespace pectin::storage {

// The provider validates the attachment before each keystore transaction.
struct RawDiskRef {
    uint32_t index;
    uint32_t attach_gen;
    uint32_t block_size;
    uint64_t total_blocks;
    uint16_t vid;
    uint16_t pid;
};

// The drive macOS starts from, with the operations of the driver that serves it.
struct StartupDisk : RawDiskRef {
    const char *name;
    bool (*read)(const RawDiskRef &, uint64_t, uint32_t, void *) noexcept;
    bool (*write)(const RawDiskRef &, uint64_t, uint32_t, const void *) noexcept;
    bool (*sync)(const RawDiskRef &) noexcept;
};

} // namespace pectin::storage
