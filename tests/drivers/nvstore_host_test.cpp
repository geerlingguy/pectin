// Each process simulates one boot with file-backed storage providers.
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <uuid/uuid.h>

#include "apple_block_raw.hpp"
#include "boot_device.hpp"
#include "keystore_identity.hpp"
#include "nvram_controller.hpp"
#include "nvstore_ean.hpp"
#include "nvme_bcm2712.hpp"
#include "sdhci_bcm2712.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"

using namespace pectin;

struct RegistryFixture {
    const char *type;
    RegistryFixture *parent;
};

static RegistryFixture g_provider{"IOBlockStorageDevice", nullptr};
static RegistryFixture g_driver{"IOBlockStorageDriver", &g_provider};
static RegistryFixture g_whole{"IOMedia", &g_driver};
static RegistryFixture g_scheme{"IOGUIDPartitionScheme", &g_whole};
static RegistryFixture g_media{"IOMedia", &g_scheme};
static RegistryFixture g_duplicate_media{"IOMedia", &g_scheme};
static RegistryFixture g_chosen{"IORegistryEntry", nullptr};
static RegistryFixture g_string{"OSString", nullptr};
static RegistryFixture g_iter{"OSCollectionIterator", nullptr};
static RegistryFixture g_matching{"OSDictionary", nullptr};
static RegistryFixture g_uuid_matching{"OSDictionary", nullptr};
static bool g_uuid_query;
static char g_queried_name[128];
static unsigned g_match_index;

extern "C" {
extern const uint8_t kpi_nv_gMetaClass_AppleNVMeEAN[64] = {};
const uint64_t kpi_vtable_OSMetaClass[64] = {};
const uint64_t kpi_vtable_IOService[400] = {};

void pectin_darwin_iolog_tramp(const char *fmt, const uint64_t *args, size_t count) {
    size_t ai = 0;
    for (const char *p = fmt; *p; ++p) {
        if (*p != '%') { putchar(*p); continue; }
        ++p;
        char spec[16] = "%";
        size_t n = 1;
        while (*p && strchr("0123456789l", *p) && n < 12) spec[n++] = *p++;
        spec[n++] = *p;
        spec[n] = 0;
        uint64_t v = ai < count ? args[ai++] : 0;
        if (*p == 's') printf("%s", reinterpret_cast<const char *>(v));
        else if (*p == 'u' || *p == 'x' || *p == 'd') {
            char s2[16]; snprintf(s2, sizeof s2, "%%%.*sll%c", (int)(n - 2 - (strstr(spec, "ll") ? 2 : 0)), spec + 1, *p);
            printf(s2, (unsigned long long)v);
        } else putchar(*p);
    }
}
void kpi_IOSleep(unsigned int ms) { usleep(ms * 1000u); }
void *kpi_IOMallocData(size_t size) { return calloc(1, size); }
void kpi_IOFreeData(void *a, size_t) { free(a); }
static pthread_cond_t g_wait_cond = PTHREAD_COND_INITIALIZER;
IOLock *kpi_IOLockAlloc(void) {
    auto *m = static_cast<pthread_mutex_t *>(malloc(sizeof(pthread_mutex_t)));
    pthread_mutex_init(m, nullptr);
    return reinterpret_cast<IOLock *>(m);
}
void kpi_IOLockLock(IOLock *l) { pthread_mutex_lock(reinterpret_cast<pthread_mutex_t *>(l)); }
void kpi_IOLockUnlock(IOLock *l) { pthread_mutex_unlock(reinterpret_cast<pthread_mutex_t *>(l)); }
void kpi_IOLockFree(IOLock *l) { free(l); }
uint64_t kpi_mach_absolute_time(void) {
    struct timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}
void kpi_nanoseconds_to_absolutetime(uint64_t ns, uint64_t *result) { *result = ns; }
int kpi_IOLockSleepDeadline(IOLock *l, void *, uint64_t deadline, uint32_t) {
    struct timespec ts{};
    ts.tv_sec = static_cast<time_t>(deadline / 1000000000ULL);
    ts.tv_nsec = static_cast<long>(deadline % 1000000000ULL);
    return pthread_cond_timedwait(&g_wait_cond, reinterpret_cast<pthread_mutex_t *>(l), &ts);
}
void kpi_IOLockWakeup(IOLock *, void *, bool oneThread) {
    if (oneThread) pthread_cond_signal(&g_wait_cond);
    else pthread_cond_broadcast(&g_wait_cond);
}
int kpi_PE_parse_boot_argn(const char *name, void *out, int max_len) {
    char env[64];
    snprintf(env, sizeof env, "BA_%s", name);
    const char *v = getenv(env);
    if (!strcmp(name, "rd")) {
        if (!v) v = "disk37s7";
        if (!v[0]) return 0;
        strncpy(static_cast<char *>(out), v, static_cast<size_t>(max_len));
        return 1;
    }
    if (!v) return 0;
    *static_cast<int *>(out) = atoi(v);
    return 1;
}
void kpi_clock_get_uptime(uint64_t *r) {
    timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    *r = (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
}
void kpi_absolutetime_to_nanoseconds(uint64_t a, uint64_t *r) { *r = a; }
void *kpi_IOCreateThread(IOThreadFunc fn, void *arg) { fn(arg); return reinterpret_cast<void *>(1); }
void kpi_OSMetaClass_ctor(OSMetaClass *, const char *, const OSMetaClass *, unsigned int) {}
void kpi_OSMetaClass_instanceConstructed(const OSMetaClass *) {}
void *kpi_OSMetaClass_preModLoad(const char *) { static int h; return &h; }
int kpi_OSMetaClass_postModLoad(void *) { return 0; }
IOService *kpi_IOService_getResourceService(void) { static uint64_t r[8]; return reinterpret_cast<IOService *>(r); }
void kpi_IOService_ctor(IOService *, const OSMetaClass *) {}
bool kpi_IOService_init(IOService *, OSDictionary *) { return true; }
bool kpi_IOService_attach(IOService *, IOService *) { return true; }
bool kpi_IOService_start(IOService *, IOService *) { return true; }
void kpi_IOService_registerService(IOService *, IOOptionBits) { printf("[harness] EAN service registered\n"); }
void kpi_IORegistryEntry_setName(void *, const char *, const IORegistryPlane *) {}
bool kpi_IORegistryEntry_setPropStr(void *, const char *k, const char *v) { printf("[harness] prop %s=%s\n", k, v); return true; }
void kpi_OSObject_retain(const OSObject *) {}
void kpi_OSObject_release(const OSObject *) {}
const IORegistryPlane *kpi_gIOServicePlane = reinterpret_cast<const IORegistryPlane *>(&g_chosen);
IORegistryEntry *kpi_IOBSDRegistryEntryForDeviceTree(const char *path) {
    return strcmp(path, "/chosen") ? nullptr : reinterpret_cast<IORegistryEntry *>(&g_chosen);
}
OSDictionary *kpi_IOBSDNameMatching(const char *name) {
    snprintf(g_queried_name, sizeof(g_queried_name), "%s", name);
    return reinterpret_cast<OSDictionary *>(&g_matching);
}
OSObject *kpi_IOService_getMatchingServices(OSDictionary *matching) {
    if (matching == reinterpret_cast<OSDictionary *>(&g_uuid_matching)) {
        // IOPropertyMatch {UUID}: the fixture IOMedia matches if its UUID equals the recorded one.
        const char *media = getenv("MEDIA_UUID");
        if (!media) media = "01234567-89AB-CDEF-0123-456789ABCDEF";
        if (strcasecmp(getenv("ROOT_PARTUUID"), media)) return nullptr;
        g_uuid_query = true;
        g_match_index = 0;
        return reinterpret_cast<OSObject *>(&g_iter);
    }
    const char *name = getenv("MATCH_BSD");
    if (!name) name = "disk37s7";
    if (strcmp(g_queried_name, name)) return nullptr;
    g_match_index = 0;
    return reinterpret_cast<OSObject *>(&g_iter);
}
OSObject *kpi_OSCollectionIterator_getNextObject(void *) {
    if (g_match_index++ == 0) return reinterpret_cast<OSObject *>(&g_media);
    return g_match_index == 2 && getenv("DUPLICATE_MEDIA") ? reinterpret_cast<OSObject *>(&g_duplicate_media) : nullptr;
}
void *kpi_OSMetaClassBase_metaCast(const void *self, const char *name) {
    if (self == &g_scheme && getenv("BAD_PROVIDER_CHAIN")) return nullptr;
    const auto *node = static_cast<const RegistryFixture *>(self);
    return strcmp(node->type, name) ? nullptr : const_cast<void *>(self);
}
IORegistryEntry *kpi_IORegistryEntry_copyParentEntry(const IORegistryEntry *self, const IORegistryPlane *) {
    return reinterpret_cast<IORegistryEntry *>(reinterpret_cast<const RegistryFixture *>(self)->parent);
}
bool kpi_IORegistryEntry_isParent(const IORegistryEntry *self, IORegistryEntry *parent,
                                 const IORegistryPlane *, bool only_parent) {
    const auto *node = reinterpret_cast<const RegistryFixture *>(self);
    return parent == reinterpret_cast<IORegistryEntry *>(node->parent) &&
           !(only_parent && node == &g_media && getenv("AMBIGUOUS_PARENT"));
}
OSObject *kpi_IORegistryEntry_copyProperty(const IORegistryEntry *self, const char *key) {
    const auto *node = reinterpret_cast<const RegistryFixture *>(self);
    const bool present = (node == &g_media && !strcmp(key, "UUID")) ||
        (node == &g_chosen && ((!strcmp(key, "root-matching") && getenv("DT_ROOT_MATCHING")) ||
                               (!strcmp(key, "boot-uuid") && getenv("DT_BOOT_UUID"))));
    return present ? reinterpret_cast<OSObject *>(&g_string) : nullptr;
}
const char *kpi_OSString_getCStringNoCopy(const void *) {
    const char *value = getenv("MEDIA_UUID");
    return value ? value : "01234567-89AB-CDEF-0123-456789ABCDEF";
}
int kpi_uuid_parse(const char *input, uint8_t out[16]) { return uuid_parse(input, out); }
uint64_t kpi_IORegistryEntry_getRegistryEntryID(void *self) {
    return self == &g_media ? 0x100000123ull : self == &g_duplicate_media ? 0x100000456ull : 0u;
}
IOByteCount kpi_IOMemoryDescriptor_getLength(const IOMemoryDescriptor *) { return 0; }
IOByteCount kpi_IOMemoryDescriptor_readBytes(IOMemoryDescriptor *, IOByteCount, void *, IOByteCount) { return 0; }
IOByteCount kpi_IOMemoryDescriptor_writeBytes(IOMemoryDescriptor *, IOByteCount, const void *, IOByteCount) { return 0; }
}

// boot_device.cpp stand-in: ROOT_PARTUUID = cmdline.txt root=PARTUUID= (root-matching installed).
namespace pectin::bootdev {
OSDictionary *copy_root_media_matching(char *label, size_t len) noexcept {
    const char *id = getenv("ROOT_PARTUUID");
    if (!id) return nullptr;
    snprintf(label, len, "PARTUUID=%s", id);
    return reinterpret_cast<OSDictionary *>(&g_uuid_matching);
}
bool booted_from_usb() noexcept { return getenv("BOOTED_FROM_USB") != nullptr; }
}  // namespace pectin::bootdev

namespace pectin::mbox {
bool prepare() noexcept { return getenv("NO_MBOX") == nullptr; }
bool is_ready() noexcept { return getenv("NO_MBOX") == nullptr; }
bool get_board_mac(uint8_t out[6]) noexcept {
    if (!is_ready()) return false;
    const char *m = getenv("MAC");
    unsigned v[6] = {0x2c, 0xcf, 0x67, 0x6e, 0x16, 0xc1};
    if (m) sscanf(m, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    for (int i = 0; i < 6; ++i) out[i] = (uint8_t)v[i];
    return true;
}
bool get_board_rev(uint32_t *out_rev) noexcept {
    if (!is_ready() || !out_rev) return false;
    *out_rev = 0xd04170u;
    return true;
}
bool get_board_serial(uint64_t *out_serial) noexcept {
    if (!is_ready() || !out_serial) return false;
    const char *s = getenv("SERIAL");
    *out_serial = s ? strtoull(s, nullptr, 16) : 0x10000000fb95848full;
    return *out_serial != 0u;
}
bool get_otp_private_key(uint8_t out_key[32]) noexcept {
    memset(out_key, 0, 32);
    if (!is_ready()) return false;
    const char *h = getenv("OTP_KEY");
    if (!h || strlen(h) != 64) return false;
    uint8_t acc = 0;
    for (int i = 0; i < 32; ++i) {
        unsigned b = 0;
        if (sscanf(h + 2 * i, "%2x", &b) != 1) return false;
        out_key[i] = static_cast<uint8_t>(b);
        acc |= out_key[i];
    }
    return acc != 0u;
}
void query_telemetry(Telemetry &t) noexcept { t.board_rev = 0xd04170u; }
}  // namespace pectin::mbox

static int g_fd = -1;
static int g_writes = 0;
using storage::RawDiskRef;

static bool match_disk(const char *bus, const IORegistryEntry *provider, RawDiskRef &ref) {
    const char *selected = getenv("STARTUP_BUS");
    if (strcmp(selected ? selected : "NVMe", bus)) return false;
    if (reinterpret_cast<const RegistryFixture *>(provider) != &g_provider || getenv("DETACHED_PROVIDER") ||
        getenv("LATE_PROVIDER")) return false;
    ref = {1, 21, 512, static_cast<uint64_t>(lseek(g_fd, 0, SEEK_END)) / 512u, 0x0781, 0x55e8};
    return true;
}
namespace fixture {
static int attached_fd(const RawDiskRef &ref) noexcept {
    return ref.index == 1 && ref.attach_gen == 21 ? g_fd : -1;
}
bool raw_read(const RawDiskRef &ref, uint64_t lba, uint32_t n, void *buf) noexcept {
    return pread(attached_fd(ref), buf, n * 512ull, lba * 512ull) == (ssize_t)(n * 512ull);
}
bool raw_write(const RawDiskRef &ref, uint64_t lba, uint32_t n, const void *buf) noexcept {
    const int fd = attached_fd(ref);
    ++g_writes;
    const char *crash = getenv("CRASH_AT_WRITE");
    if (crash && atoi(crash) == g_writes) {
        // power loss in the middle of this write: only the first half lands
        pwrite(fd, buf, (n / 2) * 512ull, lba * 512ull);
        fsync(fd);
        printf("[harness] *** POWER LOSS during write #%d (lba %llu, %u blocks) ***\n", g_writes,
               (unsigned long long)lba, n);
        _exit(3);
    }
    const char *fail = getenv("FAIL_AT_WRITE");
    if (fail && atoi(fail) == g_writes) {
        printf("[harness] write #%d fails (I/O error)\n", g_writes);
        return false;
    }
    return pwrite(fd, buf, n * 512ull, lba * 512ull) == (ssize_t)(n * 512ull);
}
bool raw_sync_cache(const RawDiskRef &ref) noexcept { return fsync(attached_fd(ref)) == 0; }
}  // namespace fixture

namespace pectin::nvme {
bool raw_disk_for_provider(const IORegistryEntry *p, RawDiskRef &ref) noexcept {
    return match_disk("NVMe", p, ref);
}
bool raw_read(const RawDiskRef &r, uint64_t lba, uint32_t n, void *b) noexcept {
    return fixture::raw_read(r, lba, n, b);
}
bool raw_write(const RawDiskRef &r, uint64_t lba, uint32_t n, const void *b) noexcept {
    return fixture::raw_write(r, lba, n, b);
}
bool raw_sync_cache(const RawDiskRef &r) noexcept { return fixture::raw_sync_cache(r); }
}  // namespace pectin::nvme

namespace pectin::sdhci {
bool raw_disk_for_provider(const IORegistryEntry *p, RawDiskRef &ref) noexcept {
    return match_disk("SD", p, ref);
}
bool raw_read(const RawDiskRef &r, uint64_t lba, uint32_t n, void *b) noexcept {
    return fixture::raw_read(r, lba, n, b);
}
bool raw_write(const RawDiskRef &r, uint64_t lba, uint32_t n, const void *b) noexcept {
    return fixture::raw_write(r, lba, n, b);
}
bool raw_sync_cache(const RawDiskRef &r) noexcept { return fixture::raw_sync_cache(r); }
}  // namespace pectin::sdhci

// Apple's USB storage: the keystore binds the IOBlockStorageDriver and its whole-disk IOMedia.
namespace pectin::apple_block {
bool raw_disk_for_driver(IORegistryEntry *driver, const IORegistryEntry *whole, RawDiskRef &ref) noexcept {
    if (reinterpret_cast<const RegistryFixture *>(driver) != &g_driver ||
        reinterpret_cast<const RegistryFixture *>(whole) != &g_whole) return false;
    return match_disk("USB", reinterpret_cast<const IORegistryEntry *>(&g_provider), ref);
}
bool raw_read(const RawDiskRef &r, uint64_t lba, uint32_t n, void *b) noexcept {
    return fixture::raw_read(r, lba, n, b);
}
bool raw_write(const RawDiskRef &r, uint64_t lba, uint32_t n, const void *b) noexcept {
    return fixture::raw_write(r, lba, n, b);
}
bool raw_sync_cache(const RawDiskRef &r) noexcept { return fixture::raw_sync_cache(r); }
}  // namespace pectin::apple_block

// The FAT volume and the file on it have their own test. Here the file is on the volume at NVRAM_AT.
namespace pectin::nvram {
bool open_file(const storage::StartupDisk &disk, uint64_t first, uint64_t blocks) noexcept {
    printf("NVRAM volume %llu+%llu on %s\n", (unsigned long long)first, (unsigned long long)blocks, disk.name);
    const char *at = getenv("NVRAM_AT");
    return at && strtoull(at, nullptr, 10) == first;
}
void no_file() noexcept { printf("NVRAM no file\n"); }
}  // namespace pectin::nvram

namespace pectin::eth {
bool get_mac_address(uint8_t[6]) noexcept { return false; }
}  // namespace pectin::eth

static uint32_t key_of(const char *s) {
    return ((uint32_t)s[0] << 24) | ((uint32_t)s[1] << 16) | ((uint32_t)s[2] << 8) | (uint32_t)s[3];
}

static void do_read(const char *k) {
    uint32_t key = key_of(k);
    uint32_t sz = pectin_nv_ean_get_size(nullptr, key);
    if (!sz) { printf("READ %s: absent\n", k); return; }
    auto *b = static_cast<uint8_t *>(malloc(sz));
    IOReturn rc = pectin_nv_ean_read(nullptr, key, b, sz);
    printf("READ %s: rc=%x size=%u fill=0x%02x updates=%u\n", k, (unsigned)rc, sz, b[sz - 1],
           pectin_nv_ean_get_update_count(nullptr, key));
    free(b);
}

// xART save(): write P, write C if absent, swap(C,P)
static void do_save(int pages, int fill) {
    uint32_t len = pages * 4096u;
    auto *b = static_cast<uint8_t *>(malloc(len));
    memset(b, fill, len);
    IOReturn r1 = pectin_nv_ean_write(nullptr, key_of("xrtP"), b, len);
    IOReturn r2 = 0;
    if (pectin_nv_ean_get_size(nullptr, key_of("xrtC")) == 0) r2 = pectin_nv_ean_write(nullptr, key_of("xrtC"), b, len);
    IOReturn r3 = pectin_nv_ean_swap(nullptr, key_of("xrtC"), key_of("xrtP"));
    printf("SAVE fill=0x%02x pages=%d: write P=%x write C=%x swap=%x\n", fill, pages, (unsigned)r1, (unsigned)r2,
           (unsigned)r3);
    free(b);
}

int main(int argc, char **argv) {
    if (argc < 2) return 2;
    g_fd = open(argv[1], O_RDWR);
    if (g_fd < 0) { perror("open"); return 2; }
    nvstore::init();
    if (!getenv("NO_DISK")) nvstore::on_startup_disk_attached();
    if (const char *root = getenv("ROOT_RESOLVED")) {
        // IOFindBSDRoot returned: ROOT_RESOLVED=<bsd name>:<registry id of that IOMedia>
        char name[32] = {};
        unsigned long long id = 0;
        sscanf(root, "%31[^:]:%llx", name, &id);
        nvstore::verify_root(id, name);
    }
    const auto &keys = keystore::current();
    printf("uid[0..3]=%02x%02x%02x%02x source=%s\n", keys.uid_key[0], keys.uid_key[1],
           keys.uid_key[2], keys.uid_key[3], keystore::uid_source_name(keys.source));
    for (int i = 2; i < argc; ++i) {
        int a = 0, b = 0;
        if (sscanf(argv[i], "save:%d:%x", &a, &b) == 2) do_save(a, b);
        else if (!strncmp(argv[i], "read:", 5)) do_read(argv[i] + 5);
        else if (sscanf(argv[i], "note:%x", &a) == 1) printf("NOTE write %d\n", nvstore::write_note(&a, sizeof a));
        else if (!strcmp(argv[i], "note")) {
            uint32_t value = 0;
            const bool ok = nvstore::read_note(&value, sizeof value);
            printf("NOTE read %d %x\n", ok, value);
        }
    }
    return 0;
}
