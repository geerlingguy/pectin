#pragma once
#include <stddef.h>
#include <stdint.h>

namespace pectin::storage::gpt {

// UEFI 2.10 chapter 5. All current targets are little-endian. Media
// buffers and individual entries need not have native alignment.
template<class T>
inline T read(const uint8_t *p) noexcept {
    T value;
    __builtin_memcpy(&value, p, sizeof value);
    return value;
}

inline bool apfs(const uint8_t *entry) noexcept {
    // 7C3457EF-0000-11AA-AA11-00306543ECAC, in GPT byte order.
    return read<uint64_t>(entry) == 0x11aa00007c3457efULL &&
           read<uint64_t>(entry + 8) == 0xacec4365300011aaULL;
}

struct Table {
    uint64_t start;
    uint32_t count, width;

    static Table parse(const uint8_t *header) noexcept {
        if (read<uint64_t>(header) != 0x5452415020494645ULL) return {};
        const auto start = read<uint64_t>(header + 72);
        const auto width = read<uint32_t>(header + 84);
        if (start < 2 || width < 128 || width > 512 || width % 8) return {};
        return {start, read<uint32_t>(header + 80), width};
    }
};

struct Partitions {
    bool hasApfs, hasRoot;

    template<class Match>
    void inspect(const uint8_t *p, uint32_t entries, uint32_t width, Match root) noexcept {
        for (uint32_t i = 0; i < entries; ++i, p += width) {
            if (!apfs(p)) continue;
            const auto first = read<uint64_t>(p + 32);
            if (!first || read<uint64_t>(p + 40) < first) continue;
            hasApfs = true;
            if (root(p)) {
                hasRoot = true;
                return;
            }
        }
    }
};

// SD supplies the beginning of the disk in one read. Accept entries that
// straddle sector boundaries, but only when both ends are in the snapshot.
template<class Match>
Partitions prefix(const uint8_t *data, unsigned sectors, Match root) noexcept {
    Partitions result{};
    if (sectors < 3) return result;
    const auto table = Table::parse(data + 512);
    if (!table.count || table.start >= sectors) return result;
    const uint64_t room = (sectors - table.start) * 512 / table.width;
    result.inspect(data + table.start * 512, room < table.count ? uint32_t(room) : table.count,
                   table.width, root);
    return result;
}

} // namespace pectin::storage::gpt
