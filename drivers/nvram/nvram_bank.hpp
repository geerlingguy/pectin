#pragma once
// The image that macOS keeps its NVRAM variables in, version 2 of Apple's CHRP layout. A Mac holds several
// banks, writes them in turn, and iBoot hands the newest intact one to the kernel. BOOT/nvram.bin holds two.
// Layout and checksums follow xnu iokit/Kernel/IONVRAMCHRPHandler.cpp. Also runs before the MMU.

#include <stdint.h>

namespace pectin::nvram {

inline constexpr uint32_t kBankBytes = 0x4000u;
inline constexpr uint32_t kBanks = 2u;
inline constexpr uint32_t kFileBytes = kBankBytes * kBanks;

constexpr uint32_t load_le32(const uint8_t *p) noexcept {
    return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 |
           static_cast<uint32_t>(p[2]) << 16 | static_cast<uint32_t>(p[3]) << 24;
}

constexpr uint32_t generation(const uint8_t *bank) noexcept { return load_le32(bank + 20); }

// XNU panics on a bank with the right name and a wrong Adler-32, so check both.
constexpr bool valid(const uint8_t *bank) noexcept {
    constexpr char name[] = "2nvram";
    for (uint32_t i = 0; i < sizeof(name) - 1u; ++i) {
        if (bank[4u + i] != static_cast<uint8_t>(name[i])) return false;
    }
    uint32_t sum = bank[0];
    for (uint32_t i = 2; i < 16u; ++i) sum += bank[i];
    while (sum > 0xffu) sum = (sum & 0xffu) + (sum >> 8);
    if (sum != bank[1]) return false;
    uint32_t low = 1u, high = 0u;
    for (uint32_t i = 20u; i < kBankBytes; ++i) {
        low += bank[i];
        if (low >= 65521u) low -= 65521u;
        high += low;
        if (high >= 65521u) high -= 65521u;
    }
    return (high << 16 | low) == load_le32(bank + 16);
}

// The bank XNU also takes for the current one, or -1.
constexpr int newest(const uint8_t *banks) noexcept {
    int found = -1;
    uint32_t last = 0u;
    for (uint32_t i = 0; i < kBanks; ++i) {
        const uint8_t *bank = banks + i * kBankBytes;
        if (!valid(bank) || generation(bank) < last) continue;
        last = generation(bank);
        found = static_cast<int>(i);
    }
    return found;
}

} // namespace pectin::nvram
