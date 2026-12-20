#include "block_io.hpp"
#include <cassert>
#include <cstdio>

using namespace pectin::storage;

static void commands() {
    const uint64_t start = (1ull << 40) + 32;
    for (unsigned sector = 512; sector <= 4096; sector *= 2) {
        for (unsigned cap = 1; cap <= 2048; cap *= 2) {
            for (unsigned n = 0; n < 257; ++n) {
                unsigned completed = 0;
                const auto p = issue(start, n, sector, cap, [&](Chunk chunk) {
                    assert(chunk.lba == start + completed);
                    assert(chunk.offset == uint64_t(completed) * sector);
                    assert(chunk.blocks && chunk.blocks <= cap && chunk.blocks <= n - completed);
                    assert(chunk.blocks == cap || chunk.blocks == n - completed);
                    assert(chunk.bytes == uint64_t(chunk.blocks) * sector);
                    completed += chunk.blocks;
                    return true;
                });
                assert(p.complete && p.bytes == uint64_t(n) * sector && completed == n);
            }
        }
    }
    const auto large = issue(start, (1ull << 32) + 1, 4096, 65536, [](Chunk c) {
        assert(c.offset == (c.lba - start) * 4096);
        return true;
    });
    assert(large.complete && large.bytes == (1ull << 44) + 4096);
    assert(!issue(0, 1, 512, 0, [](Chunk) { return true; }).complete);
}

static void failure(bool write, bool copy_error, unsigned fail) {
    unsigned calls = 0;
    auto action = [&](bool copying) {
        assert(copying == (calls % 2 == unsigned(!write)));
        ++calls;
        return copying != copy_error || (calls - 1) / 2 != fail;
    };
    auto p = issue(3, 29, 512, 8, [&](Chunk chunk) {
        return buffered(chunk, write,
            [&](uint64_t offset, uint64_t bytes) {
                assert(offset == chunk.offset && bytes == chunk.bytes);
                return action(true);
            }, [&](uint64_t block, uint32_t count) {
                assert(block == chunk.lba && count == chunk.blocks);
                return action(false);
            });
    });
    assert(!p.complete && p.bytes == fail * 4096);
    assert(calls == fail * 2 + (copy_error == write ? 1 : 2));
}

int main() {
    commands();
    for (unsigned i = 0; i < 16; ++i) failure(i & 1, i & 2, i / 4);
    puts("PASS SD and NVMe chunk limits, copy order, 64-bit offsets and partial completion");
}
