#pragma once
// Finds a file of a fixed size in the root folder of a FAT32 volume, so that a driver can update it in place.
// Read only: the file has to exist, and neither the folder nor the allocation table ever changes.
// Names and offsets follow Microsoft's FAT specification, version 1.03.

#include "raw_disk.hpp"

namespace pectin::storage {

inline constexpr uint32_t kFileBlock = 512u;

template <uint32_t Bytes>
struct Fat32File {
    static_assert(Bytes % kFileBlock == 0u);
    uint32_t cluster_blocks;
    uint64_t clusters[Bytes / kFileBlock]; // first block of each cluster

    // Reads or writes a block-aligned part of the file.
    bool read(const StartupDisk &disk, uint32_t offset, uint8_t *data, uint32_t bytes) const noexcept {
        return each(offset, bytes, [&](uint64_t block, uint32_t count) {
            const bool ok = disk.read(disk, block, count, data);
            data += count * kFileBlock;
            return ok;
        });
    }
    bool write(const StartupDisk &disk, uint32_t offset, const uint8_t *data, uint32_t bytes) const noexcept {
        return each(offset, bytes, [&](uint64_t block, uint32_t count) {
            const bool ok = disk.write(disk, block, count, data);
            data += count * kFileBlock;
            return ok;
        });
    }

    // `sector` is one block of scratch memory. `name` is padded as on disk, such as "NVRAM   BIN".
    bool find(const StartupDisk &disk, uint64_t first, uint64_t blocks, const char (&name)[12],
              uint8_t *sector) noexcept {
        if (disk.block_size != kFileBlock || !disk.read(disk, first, 1u, sector)) return false;
        const uint32_t reserved = le16(sector + 14), copies = sector[16], fat_blocks = le32(sector + 36);
        const uint64_t total = le32(sector + 32);
        const uint32_t root = le32(sector + 44);
        cluster_blocks = sector[13];
        if (sector[510] != 0x55u || sector[511] != 0xaau || le16(sector + 11) != kFileBlock || !reserved || !copies ||
            !cluster_blocks || (cluster_blocks & (cluster_blocks - 1u)) || le16(sector + 17) || le16(sector + 22) ||
            !fat_blocks || (le16(sector + 40) & 0x80u) || total > blocks) return false; // 0x80: only one FAT is live
        const uint64_t data = reserved + static_cast<uint64_t>(copies) * fat_blocks;
        if (data >= total) return false;
        const uint64_t count = (total - data) / cluster_blocks;
        if (count < 65525u || count + 2u > static_cast<uint64_t>(fat_blocks) * 128u) return false;

        const auto in_volume = [&](uint32_t cluster) { return cluster >= 2u && cluster < count + 2u; };
        const auto block_of = [&](uint32_t cluster) {
            return first + data + static_cast<uint64_t>(cluster - 2u) * cluster_blocks;
        };
        // 0 on a read error, which is no valid cluster either.
        const auto next = [&](uint32_t cluster) -> uint32_t {
            if (!disk.read(disk, first + reserved + cluster / 128u, 1u, sector)) return 0u;
            return le32(sector + cluster % 128u * 4u) & 0x0fffffffu;
        };

        uint32_t start = 0u;
        uint32_t folder = root;
        for (uint32_t left = kFolderEntries / (cluster_blocks * 16u) + 1u; !start && in_volume(folder) && left; --left) {
            for (uint32_t b = 0; b < cluster_blocks && !start; ++b) {
                if (!disk.read(disk, block_of(folder) + b, 1u, sector)) return false;
                for (const uint8_t *e = sector; e < sector + kFileBlock; e += 32) {
                    if (e[0] == 0u) return false; // end of the folder
                    if ((e[11] & 0x18u) || !same(e, name)) continue; // long names, the label and folders
                    if (le32(e + 28) != Bytes) return false;
                    start = le16(e + 20) << 16 | le16(e + 26);
                    break;
                }
            }
            if (!start) folder = next(folder);
        }
        const uint32_t cluster_bytes = cluster_blocks * kFileBlock;
        uint32_t cluster = start & 0x0fffffffu;
        for (uint32_t offset = 0, i = 0; offset < Bytes; offset += cluster_bytes, ++i) {
            if (!in_volume(cluster)) return false;
            clusters[i] = block_of(cluster);
            cluster = next(cluster);
        }
        return cluster >= 0x0ffffff8u; // end of the chain
    }

private:
    static constexpr uint32_t kFolderEntries = 65536u; // the most a FAT folder can have

    static uint32_t le16(const uint8_t *p) noexcept { return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8; }
    static uint32_t le32(const uint8_t *p) noexcept { return le16(p) | le16(p + 2) << 16; }
    static bool same(const uint8_t *entry, const char (&name)[12]) noexcept {
        for (uint32_t i = 0; i < 11u; ++i) if (entry[i] != static_cast<uint8_t>(name[i])) return false;
        return true;
    }

    template <class Transfer>
    bool each(uint32_t offset, uint32_t bytes, Transfer transfer) const noexcept {
        if (offset % kFileBlock || bytes % kFileBlock || offset > Bytes || bytes > Bytes - offset) return false;
        for (uint32_t block = offset / kFileBlock, end = block + bytes / kFileBlock; block < end;) {
            const uint32_t inside = block % cluster_blocks;
            const uint32_t count = end - block < cluster_blocks - inside ? end - block : cluster_blocks - inside;
            if (!transfer(clusters[block / cluster_blocks] + inside, count)) return false;
            block += count;
        }
        return true;
    }
};

} // namespace pectin::storage
