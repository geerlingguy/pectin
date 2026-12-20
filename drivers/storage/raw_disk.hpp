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

} // namespace pectin::storage
