#include "sdhci/card_layout.hpp"
#include "block_io.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>

namespace card = pectin::sdhci::card;
namespace gpt = pectin::storage::gpt;
using card::put;
using card::Repair;

static constexpr uint8_t apfs[] = {
    0xef, 0x57, 0x34, 0x7c, 0x00, 0x00, 0xaa, 0x11,
    0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac
};
static void partition(uint8_t *p, bool recorded) {
    memcpy(p, apfs, sizeof apfs);
    p[16] = recorded ? 7 : 9;
    put(p + 32, uint64_t{40});
    put(p + 40, uint64_t{54});
}
static bool recorded(const uint8_t *entry) { return entry[16] == 7; }

static void header(uint8_t *p, uint64_t location, uint64_t other, uint64_t table) {
    memcpy(p, "EFI PART", 8);
    put(p + 8, 0x10000u);
    put(p + 12, 92u);
    put(p + 24, location);
    put(p + 32, other);
    put(p + 40, uint64_t{34});
    put(p + 48, uint64_t{94});
    put(p + 72, table);
    put(p + 80, 128u);
    put(p + 84, 128u);
}

static void snapshot() {
    uint8_t storage[34 * 512 + 1]{};
    auto *disk = storage + 1;
    auto *h = disk + 512;
    header(h, 1, 127, 2);
    put(h + 84, 136u);
    auto *entry = disk + 1024 + 3 * 136;
    partition(entry, true);
    assert(!gpt::prefix(disk, 3, recorded).hasApfs);
    assert(gpt::prefix(disk, 4, recorded).hasRoot);
    put(entry + 40, uint64_t{39});
    assert(!gpt::prefix(disk, 4, recorded).hasRoot);
    put(h + 72, UINT64_MAX);
    assert(!gpt::prefix(disk, 34, recorded).hasApfs);
}

enum class Fault { None, Primary, Entries, Backup, Header, Geometry, Read, Write, Readback };
static void repair(Fault fault, bool request) {
    uint8_t disk[128 * 512]{}, work[card::programmedBytes];
    auto *backup = disk + 127 * 512;
    auto *entries = disk + 95 * 512;
    partition(entries, true);
    memcpy(disk + 1024, entries, 16384);
    header(backup, 127, 1, 95);
    put(backup + 88, card::checksum(entries, 16384));
    if (fault == Fault::Geometry) put(backup + 48, uint64_t{95});
    put(backup + 16, card::checksum(backup, 92));
    if (fault == Fault::Header) ++backup[16];
    if (fault == Fault::Entries) ++disk[1024];
    if (fault == Fault::Primary) disk[300] = 9;
    if (fault == Fault::Backup) ++entries[16];
    uint8_t original[sizeof disk];
    memcpy(original, disk, sizeof disk);
    unsigned reads = 0, writes = 0;
    auto transfer = [&](uint64_t lba, unsigned n, bool read, uint8_t *buf) {
        assert(lba + n <= 128 && buf >= work && buf + 512 * n <= work + sizeof work);
        if (read) {
            ++reads;
            if ((fault == Fault::Read && reads == 2) || (fault == Fault::Readback && reads == 3))
                return false;
            memcpy(buf, disk + lba * 512, n * 512);
        } else {
            assert(request && lba == 0 && n == 2 && reads == 2);
            ++writes;
            if (fault == Fault::Write) return false;
            memcpy(disk, buf, 1024);
        }
        return true;
    };
    Repair outcome{};
    auto scan = [&] { return card::inspect(work, {sizeof work}, 128, request, outcome, transfer, recorded); };
    auto found = scan();
    if (!request || (fault != Fault::None && fault != Fault::Readback)) {
        assert(!found.hasApfs && !writes == (fault != Fault::Write));
        assert(outcome == (!request ? Repair::None : fault == Fault::Write ? Repair::Failed : Repair::Refused));
        assert(!memcmp(original, disk, sizeof disk));
        if (!request) assert(reads == 1);
        return;
    }
    assert(reads == 3 && writes == 1 && outcome == Repair::Written);
    assert(found.hasRoot == (fault != Fault::Readback));
    assert(!memcmp(original + 1024, disk + 1024, sizeof disk - 1024));
    assert(disk[450] == 0xee && disk[510] == 0x55 && disk[511] == 0xaa);
    assert(gpt::read<uint32_t>(disk + 458) == 127);
    assert(scan().hasRoot && writes == 1 && reads == 4 && outcome == Repair::Refused);
    auto *primary = disk + 512;
    assert(gpt::read<uint64_t>(primary + 24) == 1 && gpt::read<uint64_t>(primary + 32) == 127);
    assert(gpt::read<uint64_t>(primary + 72) == 2);
    auto crc = gpt::read<uint32_t>(primary + 16);
    put(primary + 16, 0u);
    assert(card::checksum(primary, 92) == crc);
}

int main() {
    auto *sample = reinterpret_cast<const uint8_t *>("123456789");
    assert(card::checksum(sample, 9) == 0xcbf43926);
    snapshot();
    repair(Fault::None, false);
    for (unsigned i = 0; i <= unsigned(Fault::Readback); ++i) repair(Fault(i), true);
    const card::Capacity capacities[] = {{card::dmaBytes}, {card::programmedBytes}};
    for (auto buffer : capacities) {
        uint64_t next = 0;
        auto r = pectin::storage::issue(0, 16384, 512, buffer.blocks(), [&](auto chunk) {
            assert(chunk.lba == next && chunk.bytes <= buffer.bytes);
            next += chunk.blocks;
            return true;
        });
        assert(r.complete && next == 16384 && r.bytes == 8 * 1024 * 1024);
    }
    puts("PASS SD partition discovery, header repair in memory and transfer capacities");
}
