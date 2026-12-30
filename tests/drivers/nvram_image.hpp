#pragma once
// NVRAM banks and a FAT32 volume for the NVRAM tests.
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>

#include <vector>

#include "nvram_bank.hpp"

inline void put(uint8_t *at, uint32_t value, int bytes) {
    for (int i = 0; i < bytes; ++i) at[i] = static_cast<uint8_t>(value >> (8 * i));
}

// Builds a bank the way xnu's nvram_set_apple_header() does.
inline std::vector<uint8_t> bank(uint32_t generation, uint8_t fill) {
    std::vector<uint8_t> b(pectin::nvram::kBankBytes, fill);
    memset(b.data(), 0, 32);
    b[0] = 0x5a;
    memcpy(b.data() + 4, "2nvram", 6);
    put(b.data() + 2, 2, 2);
    put(b.data() + 20, generation, 4);
    uint32_t low = 1, high = 0;
    for (size_t i = 20; i < b.size(); ++i) {
        low = (low + b[i]) % 65521;
        high = (high + low) % 65521;
    }
    put(b.data() + 16, high << 16 | low, 4);
    uint32_t sum = b[0];
    for (int i = 2; i < 16; ++i) sum += b[i];
    while (sum >> 8) sum = (sum & 0xff) + (sum >> 8);
    b[1] = static_cast<uint8_t>(sum);
    return b;
}

struct FatVolume {
    static constexpr uint32_t kFirst = 2048, kReserved = 32, kCount = 65600, kFat = (kCount + 2 + 127) / 128;
    static constexpr uint32_t kData = kReserved + 2 * kFat;
    uint32_t cluster_blocks;
    std::vector<uint32_t> chain; // clusters of nvram.bin
    uint8_t *disk; // shared, so that what a child process writes stays
    uint64_t bytes;

    uint32_t blocks() const { return kData + kCount * cluster_blocks; }
    uint8_t *at(uint32_t block) { return disk + (kFirst + block) * 512ull; }
    uint8_t *cluster(uint32_t n) { return at(kData + (n - 2) * cluster_blocks); }
    void link(uint32_t from, uint32_t to) { put(at(kReserved) + from * 4, to, 4); }

    static void entry(uint8_t *e, const char *name, uint8_t attributes, uint32_t start, uint32_t size) {
        memcpy(e, name, 11);
        e[11] = attributes;
        put(e + 20, start >> 16, 2);
        put(e + 26, start & 0xffff, 2);
        put(e + 28, size, 4);
    }

    // The folder spans clusters 2 and 9, and nvram.bin sits in its second one.
    FatVolume(uint32_t per_cluster, bool fragmented) : cluster_blocks(per_cluster) {
        bytes = (kFirst + blocks()) * 512ull;
        void *memory = mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANON | MAP_NORESERVE, -1, 0);
        assert(memory != MAP_FAILED);
        disk = static_cast<uint8_t *>(memory);
        uint8_t *b = at(0);
        put(b + 11, 512, 2);
        b[13] = static_cast<uint8_t>(per_cluster);
        put(b + 14, kReserved, 2);
        b[16] = 2;
        put(b + 32, blocks(), 4);
        put(b + 36, kFat, 4);
        put(b + 44, 2, 4);
        b[510] = 0x55, b[511] = 0xaa;
        link(2, 9);
        link(9, 0x0fffffff);
        entry(cluster(2), "NVRAM   BIN", 0x08, 0, 0); // a volume with the same name
        for (uint32_t i = 1; i < per_cluster * 16; ++i) entry(cluster(2) + i * 32, "\xe5VRAM   BIN", 0x20, 0, 0); // deleted
        entry(cluster(9), "KERNEL  IMG", 0x20, 5000, 100);
        const uint32_t clusters = (pectin::nvram::kFileBytes + per_cluster * 512 - 1) / (per_cluster * 512);
        for (uint32_t i = 0; i < clusters; ++i) chain.push_back(fragmented ? 65590 - i * 3 : 100 + i);
        for (uint32_t i = 0; i < clusters; ++i) link(chain[i], i + 1 < clusters ? chain[i + 1] : 0x0ffffff8);
        entry(cluster(9) + 32, "NVRAM   BIN", 0x20, chain[0], pectin::nvram::kFileBytes);
    }

    ~FatVolume() { munmap(disk, bytes); }

    // The block of the volume that holds this part of nvram.bin.
    uint8_t *file_block(uint32_t n) { return cluster(chain[n / cluster_blocks]) + n % cluster_blocks * 512; }
    bool in_file(uint64_t lba) {
        for (uint32_t n = 0; n < pectin::nvram::kFileBytes / 512; ++n) if (file_block(n) == disk + lba * 512) return true;
        return false;
    }
    void set(const std::vector<uint8_t> &file) {
        for (uint32_t o = 0; o < file.size(); o += 512)
            memcpy(file_block(o / 512), file.data() + o, 512);
    }
    std::vector<uint8_t> get() {
        std::vector<uint8_t> file(pectin::nvram::kFileBytes);
        for (uint32_t o = 0; o < file.size(); o += 512)
            memcpy(file.data() + o, file_block(o / 512), 512);
        return file;
    }
};
