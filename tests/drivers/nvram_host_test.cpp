// NVRAM from one start of macOS to the next: the handover before the kernel, the controller, and nvram.bin on a
// FAT32 volume in memory. Each child process is one start.
#include "vma2_kpi.hpp"

#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

#include "nvram_controller.hpp"
#include "nvram_image.hpp"

using namespace pectin;
using Bytes = std::vector<uint8_t>;

extern "C" bool boot_nvram(const uint8_t *tree, uintptr_t limit, uint8_t *proxy, uint8_t *banks, uint32_t *current);

namespace {
constexpr uint32_t kBank = nvram::kBankBytes;
int chosen, banks_property, resources;
Bytes banks_in_tree;
bool removed;
IOService *controller;
FatVolume *volume;
int fail_write, tear_write, writes, syncs;

Bytes operator+(Bytes a, const Bytes &b) { a.insert(a.end(), b.begin(), b.end()); return a; }
const Bytes blank(kBank);

bool disk_read(const storage::RawDiskRef &, uint64_t lba, uint32_t n, void *out) noexcept {
    assert((lba + n) * 512 <= volume->bytes);
    memcpy(out, volume->disk + lba * 512, n * 512ull);
    return true;
}
bool disk_write(const storage::RawDiskRef &, uint64_t lba, uint32_t n, const void *in) noexcept {
    for (uint32_t i = 0; i < n; ++i) assert(volume->in_file(lba + i));
    if (++writes == fail_write) return false;
    memcpy(volume->disk + lba * 512, in, (writes == tear_write ? n / 2 : n) * 512ull);
    if (writes == tear_write) _exit(3); // the power goes
    return true;
}
bool disk_sync(const storage::RawDiskRef &) noexcept { ++syncs; return true; }

bool open_file() {
    storage::StartupDisk d{};
    d.block_size = 512;
    d.total_blocks = volume->bytes / 512;
    d.name = "test";
    d.read = disk_read, d.write = disk_write, d.sync = disk_sync;
    return nvram::open_file(d, FatVolume::kFirst, volume->blocks());
}

template <class Fn> Fn slot(uint32_t index) { return reinterpret_cast<Fn>((*reinterpret_cast<uint64_t **>(controller))[index]); }
IOReturn transfer(uint32_t index, uint64_t at, Bytes &data) {
    return slot<IOReturn (*)(void *, uint64_t, uint8_t *, uint64_t)>(index)(controller, at, data.data(), data.size());
}

// A flattened tree with the two properties the firmware adds for an initramfs.
std::vector<uint64_t> firmware_tree(uint64_t from, uint64_t to) {
    Bytes t(40);
    const auto word = [&](uint32_t v) { for (int i = 24; i >= 0; i -= 8) t.push_back(static_cast<uint8_t>(v >> i)); };
    const auto text = [&](const char *v) { t.insert(t.end(), v, v + strlen(v) + 1); while (t.size() % 4) t.push_back(0); };
    const auto cell = [&](uint32_t name, uint64_t v) { word(3), word(8), word(name), word(static_cast<uint32_t>(v >> 32)), word(static_cast<uint32_t>(v)); };
    t.resize(56); // an empty memory reservation block
    word(1), text(""), word(1), text("chosen");
    cell(0, from), cell(19, to);
    word(2), word(2), word(9);
    const uint32_t strings = static_cast<uint32_t>(t.size());
    text("linux,initrd-start"), t.resize(strings + 19), text("linux,initrd-end");
    const uint32_t size = static_cast<uint32_t>(t.size());
    const uint32_t header[] = {0xd00dfeed, size, 56, strings, 40, 17, 16, 0, 36, strings - 56};
    for (int i = 0; i < 10; ++i) for (int b = 0; b < 4; ++b) t[i * 4 + b] = static_cast<uint8_t>(header[i] >> (24 - 8 * b));
    std::vector<uint64_t> aligned((size + 7) / 8);
    memcpy(aligned.data(), t.data(), size);
    return aligned;
}

struct Handover {
    Bytes proxy = bank(1, 0), banks = bank(1, 0) + blank; // as packed
    uint32_t current = 0;
    bool loaded = false;

    explicit Handover(const Bytes &file, size_t bytes = nvram::kFileBytes) {
        const auto from = reinterpret_cast<uint64_t>(file.data());
        const auto tree = firmware_tree(from, from + bytes);
        loaded = boot_nvram(reinterpret_cast<const uint8_t *>(tree.data()), UINTPTR_MAX, proxy.data(), banks.data(), &current);
        // What XNU goes by: the variables, the bank they are from, and an Adler-32 it would panic on.
        assert(nvram::valid(proxy.data()) && proxy == Bytes(banks.begin() + current * kBank, banks.begin() + (current + 1) * kBank));
        assert(nvram::newest(banks.data()) == static_cast<int>(current));
    }

    void start_kernel() const {
        banks_in_tree = banks;
        assert(nvram::register_controller() && controller && removed);
    }

    // One save in the order of xnu's serializeVariables().
    IOReturn save(uint32_t generation, uint8_t fill) {
        Bytes b = bank(generation, fill);
        current = (current + 1) % 2;
        assert(slot<IOReturn (*)(void *, uint32_t)>(kpi::kSlotNvramSelect)(controller, current) == kIOReturnSuccess);
        assert(slot<IOReturn (*)(void *)>(kpi::kSlotNvramEraseBank)(controller) == kIOReturnSuccess);
        const IOReturn result = transfer(kpi::kSlotNvramWrite, 0, b);
        Bytes back(kBank);
        assert(transfer(kpi::kSlotNvramRead, 0, back) == kIOReturnSuccess && back == b);
        return result;
    }
};

// Returns 0, or 3 after a power loss.
template <class Fn> int start(Fn body) {
    fflush(stdout);
    const pid_t child = fork();
    if (!child) {
        body();
        fflush(stdout);
        _exit(0);
    }
    int status = 0;
    waitpid(child, &status, 0);
    assert(WIFEXITED(status));
    return WEXITSTATUS(status);
}

void check(uint32_t cluster_blocks, bool fragmented) {
    FatVolume v(cluster_blocks, fragmented);
    volume = &v;
    const Bytes empty = bank(1, 0) + blank;

    // A new drive. What macOS saves before the drive is open reaches it as well.
    v.set(empty);
    assert(!start([&] {
        Handover h(v.get());
        assert(h.loaded);
        h.start_kernel();
        assert(h.save(2, 0x11) == kIOReturnSuccess && !writes);
        assert(open_file() && syncs == 1);
        assert(v.get() == bank(1, 0) + bank(2, 0x11));
        assert(h.save(3, 0x22) == kIOReturnSuccess && h.save(4, 0x33) == kIOReturnSuccess && syncs == 3);
        assert(!open_file());
        Bytes some(16);
        assert(transfer(kpi::kSlotNvramRead, kBank - 8, some) == kIOReturnBadArgument);
        assert(slot<IOReturn (*)(void *, uint32_t)>(kpi::kSlotNvramSelect)(controller, 2) == kIOReturnBadArgument);
    }));
    const Bytes saved = bank(3, 0x22) + bank(4, 0x33);
    assert(v.get() == saved);

    // The next start has the values, and writes nothing on its own.
    assert(Handover(saved).proxy == bank(4, 0x33));
    assert(!start([&] {
        Handover(v.get()).start_kernel();
        assert(open_file() && !writes);
    }));

    // The power goes at each write in turn. The next start has the values from before or after, and can save again.
    int losses = 0;
    for (int n = 1;; ++n) {
        v.set(saved);
        const int code = start([&] {
            Handover h(v.get());
            h.start_kernel();
            assert(open_file());
            tear_write = n;
            (void)h.save(5, 0x55);
        });
        const Handover next(v.get());
        assert(next.proxy == (code ? bank(4, 0x33) : bank(5, 0x55)));
        assert(!start([&] {
            Handover h = next;
            h.start_kernel();
            assert(open_file() && !writes);
            assert(h.save(6, 0x66) == kIOReturnSuccess);
        }));
        assert(Handover(v.get()).proxy == bank(6, 0x66));
        if (!code) break;
        ++losses;
    }
    assert(losses);

    // A failed write reaches macOS, and nothing is written after it.
    v.set(saved);
    assert(!start([&] {
        Handover h(v.get());
        h.start_kernel();
        assert(open_file());
        fail_write = 1;
        assert(h.save(5, 0x55) != kIOReturnSuccess && h.save(6, 0x66) != kIOReturnSuccess && writes == 1);
    }));
    assert(Handover(v.get()).proxy == bank(4, 0x33));

    // Somebody replaced the file while macOS runs.
    assert(!start([&] {
        Handover h(v.get());
        h.start_kernel();
        assert(open_file());
        v.set(Bytes(nvram::kFileBytes, 0x77));
        assert(h.save(5, 0x55) != kIOReturnSuccess && !writes);
    }));

    // The firmware loaded another drive's file, or none: this one stays as it is.
    v.set(saved);
    for (const Bytes &loaded : {bank(8, 1) + bank(9, 2), empty}) assert(!start([&] {
        Handover h(loaded);
        h.start_kernel();
        assert(!open_file());
        nvram::no_file();
        assert(h.save(10, 3) == kIOReturnSuccess && !writes);
    }));

    // Wrong size, a broken chain, a volume without the file.
    const auto refused = [&] {
        assert(!start([&] {
            Handover(saved).start_kernel();
            assert(!open_file() && !writes);
        }));
    };
    uint8_t *entry = v.cluster(9) + 32;
    put(entry + 28, nvram::kFileBytes - 1, 4), refused(), put(entry + 28, nvram::kFileBytes, 4);
    v.link(v.chain.back(), 77), refused(), v.link(v.chain.back(), 0);
    refused(), v.link(v.chain.back(), 0x0fffffff);
    entry[0] = 0xe5, refused(), entry[0] = 'N';
    assert(!start([&] { Handover(saved).start_kernel(); assert(open_file()); }));
    printf("PASS %u-block clusters%s, %d power losses\n", cluster_blocks, fragmented ? ", fragmented" : "", losses);
}
} // namespace

struct pectin::OSMetaClass {};
extern "C" {
const OSMetaClass kpi_gMetaClass_IONVRAMController{};
const uint64_t kpi_vtable_OSMetaClass[64] = {};
const uint64_t kpi_vtable_IONVRAMController[400] = {};
void pectin_darwin_iolog_tramp(const char *, const uint64_t *, size_t) {}
void *kpi_IOMallocData(size_t size) { return calloc(1, size); }
void kpi_IOFreeData(void *p, size_t) { free(p); }
IOLock *kpi_IOLockAlloc() { static int l; return reinterpret_cast<IOLock *>(&l); }
void kpi_IOLockLock(IOLock *l) { auto *held = reinterpret_cast<int *>(l); assert(!*held); *held = 1; }
void kpi_IOLockUnlock(IOLock *l) { auto *held = reinterpret_cast<int *>(l); assert(*held); *held = 0; }
void kpi_OSMetaClass_ctor(OSMetaClass *, const char *, const OSMetaClass *, unsigned) {}
void kpi_OSMetaClass_instanceConstructed(const OSMetaClass *) {}
void *kpi_OSMetaClass_preModLoad(const char *) { return &resources; }
int kpi_OSMetaClass_postModLoad(void *) { return 0; }
IOService *kpi_IOService_getResourceService() { return reinterpret_cast<IOService *>(&resources); }
void kpi_IONVRAMController_ctor(IOService *, const OSMetaClass *) {}
bool kpi_IOService_init(IOService *, OSDictionary *) { return true; }
bool kpi_IOService_attach(IOService *, IOService *) { return true; }
bool kpi_IOService_start(IOService *, IOService *) { return true; }
void kpi_IONVRAMController_registerService(IOService *self, IOOptionBits) { controller = self; }
void kpi_IORegistryEntry_setName(void *, const char *, const IORegistryPlane *) {}
bool kpi_IORegistryEntry_setPropStr(void *, const char *, const char *) { return true; }
void kpi_IORegistryEntry_removeProperty(void *entry, const char *key) {
    removed = entry == &chosen && !strcmp(key, "pectin-nvram-banks");
}
void kpi_OSObject_release(const OSObject *) {}
IORegistryEntry *kpi_IOBSDRegistryEntryForDeviceTree(const char *path) {
    return strcmp(path, "/chosen") ? nullptr : reinterpret_cast<IORegistryEntry *>(&chosen);
}
OSObject *kpi_IORegistryEntry_copyProperty(const IORegistryEntry *, const char *key) {
    return strcmp(key, "pectin-nvram-banks") ? nullptr : reinterpret_cast<OSObject *>(&banks_property);
}
void *kpi_OSMetaClassBase_metaCast(const void *self, const char *) { return const_cast<void *>(self); }
unsigned kpi_OSData_getLength(const OSData *) { return static_cast<unsigned>(banks_in_tree.size()); }
const void *kpi_OSData_getBytesNoCopy(const OSData *) { return banks_in_tree.data(); }
}

int main(int argc, char **argv) {
    // The file the installer creates.
    assert(argc == 2);
    Bytes created(nvram::kFileBytes + 1);
    FILE *f = fopen(argv[1], "rb");
    assert(f && fread(created.data(), 1, created.size(), f) == nvram::kFileBytes && !fclose(f));
    created.resize(nvram::kFileBytes);
    assert(nvram::newest(created.data()) == 0 && Handover(created).loaded);
    assert(!nvram::valid(created.data() + kBank));

    // Nothing usable: macOS starts with empty NVRAM, as before.
    for (const Handover &h : {Handover(created, 0), Handover(created, kBank), Handover(Bytes(nvram::kFileBytes, 0xff))})
        assert(!h.loaded && h.proxy == bank(1, 0) && h.current == 0);
    // XNU would overwrite the good bank if it saw the torn one's header, so that one is blank.
    Bytes torn = bank(3, 1) + bank(4, 2);
    torn.back() ^= 1;
    const Handover h(torn);
    assert(h.loaded && h.current == 0 && h.banks == bank(3, 1) + blank);

    check(1, true), check(8, false), check(8, true), check(64, false);
}
