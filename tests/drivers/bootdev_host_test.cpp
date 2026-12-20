// One firmware FDT per boot, followed by SD probes in the form sd:<apfs 0|1>:<GUID or ->.
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <uuid/uuid.h>

#include "boot_device.hpp"
#include "header_config.hpp"
#include "vma2_kpi.hpp"

using namespace pectin;

struct Fixture {
    const char *type;
};
static Fixture g_chosen{"IORegistryEntry"};
static Fixture g_fdt_prop{"OSData"};
static Fixture g_dict{"OSDictionary"};
static Fixture g_string{"OSString"};
static uint8_t g_fdt_range[16];
static bool g_have_range;
static char g_root_matching[512];
static char g_uuid_string[64];

extern "C" {
// This fixture exercises disk selection without a platform service or a
// background boot UUID publisher. Fail if it ever tries to start a thread.
const IORegistryPlane *kpi_gIOServicePlane = nullptr;
int kpi_PE_parse_boot_argn(const char *, void *, int) { return 0; }
IOService *kpi_IOService_getPlatform() { return nullptr; }
bool kpi_IORegistryEntry_setPropStr(void *, const char *, const char *) { abort(); }
bool kpi_IORegistryEntry_setPropU64(void *, const char *, uint64_t, unsigned int) { abort(); }
IORegistryEntry *kpi_IORegistryEntry_copyParentEntry(const IORegistryEntry *, const IORegistryPlane *) { abort(); }
void *kpi_IOCreateThread(IOThreadFunc, void *) { abort(); }
void kpi_IOExitThread() { abort(); }
void kpi_IOSleep(unsigned int) { abort(); }

void pectin_darwin_iolog_tramp(const char *fmt, const uint64_t *args, size_t count) {
    size_t ai = 0;
    for (const char *p = fmt; *p; ++p) {
        if (*p != '%') { putchar(*p); continue; }
        ++p;
        while (*p && strchr("0123456789l", *p)) ++p;
        uint64_t v = ai < count ? args[ai++] : 0;
        if (*p == 's') printf("%s", reinterpret_cast<const char *>(v));
        else if (*p == 'u' || *p == 'd') printf("%llu", (unsigned long long)v);
        else if (*p == 'x') printf("%llx", (unsigned long long)v);
        else putchar(*p);
    }
}
IORegistryEntry *kpi_IOBSDRegistryEntryForDeviceTree(const char *path) {
    return strcmp(path, "/chosen") ? nullptr : reinterpret_cast<IORegistryEntry *>(&g_chosen);
}
OSObject *kpi_IORegistryEntry_copyProperty(const IORegistryEntry *self, const char *key) {
    if (self == reinterpret_cast<const IORegistryEntry *>(&g_chosen)) {
        if (!strcmp(key, "firmware-fdt") && g_have_range) return reinterpret_cast<OSObject *>(&g_fdt_prop);
        if (!strcmp(key, "root-matching") && getenv("DT_ROOT_MATCHING")) return reinterpret_cast<OSObject *>(&g_string);
        if (!strcmp(key, "boot-uuid") && getenv("DT_BOOT_UUID")) return reinterpret_cast<OSObject *>(&g_string);
    }
    return nullptr;
}
void *kpi_OSMetaClassBase_metaCast(const void *self, const char *name) {
    return strcmp(static_cast<const Fixture *>(self)->type, name) ? nullptr : const_cast<void *>(self);
}
const void *kpi_OSData_getBytesNoCopy(const OSData *) { return g_fdt_range; }
unsigned int kpi_OSData_getLength(const OSData *) { return getenv("BAD_RANGE_LEN") ? 12u : 16u; }
void kpi_OSObject_release(const OSObject *) {}
void kpi_OSObject_retain(const OSObject *) {}
uintptr_t kpi_ml_io_map(uint64_t pa, uint64_t) { return static_cast<uintptr_t>(pa); }  // identity
void *kpi_IOMallocData(size_t n) { return calloc(1, n); }
void kpi_IOFreeData(void *p, size_t) { free(p); }
int kpi_uuid_parse(const char *in, uint8_t out[16]) { return uuid_parse(in, out); }
OSData *kpi_OSData_withBytes(const void *bytes, unsigned int n) {
    snprintf(g_root_matching, sizeof g_root_matching, "%.*s", (int)n, static_cast<const char *>(bytes));
    if (strlen(g_root_matching) + 1u != n) printf("[harness] root-matching is not NUL-terminated\n");
    return reinterpret_cast<OSData *>(&g_fdt_prop);
}
bool kpi_IORegistryEntry_setPropObj(void *self, const char *key, OSObject *) {
    if (self == &g_chosen && !strcmp(key, "root-matching")) printf("[harness] /chosen root-matching = %s\n", g_root_matching);
    return true;
}
OSDictionary *kpi_IOService_serviceMatching(const char *name, OSDictionary *) {
    printf("[harness] serviceMatching(%s)\n", name);
    return reinterpret_cast<OSDictionary *>(&g_dict);
}
OSDictionary *kpi_OSDictionary_withCapacity(uint32_t) { return reinterpret_cast<OSDictionary *>(&g_dict); }
OSObject *kpi_OSString_withCString(const char *s) {
    snprintf(g_uuid_string, sizeof g_uuid_string, "%s", s);
    return reinterpret_cast<OSObject *>(&g_string);
}
bool kpi_OSDictionary_setObject(OSDictionary *, const char *key, const OSObject *obj) {
    if (obj == reinterpret_cast<const OSObject *>(&g_string)) printf("[harness] match %s = %s\n", key, g_uuid_string);
    return true;
}
// root_resolved() is exercised on the Pi; on the host there is no IOMedia.
OSDictionary *kpi_IOBSDNameMatching(const char *) { return nullptr; }
OSObject *kpi_IOService_getMatchingServices(OSDictionary *) { return nullptr; }
OSObject *kpi_OSCollectionIterator_getNextObject(void *) { return nullptr; }
uint64_t kpi_IORegistryEntry_getRegistryEntryID(void *) { return 0; }
const char *kpi_OSString_getCStringNoCopy(const void *) { return ""; }
}

int main(int argc, char **argv) {
    if (argc < 2) return 2;
    void *fdt = nullptr;
    if (strcmp(argv[1], "-")) {
        int fd = open(argv[1], O_RDONLY);
        if (fd < 0) { perror("open"); return 2; }
        const off_t size = lseek(fd, 0, SEEK_END);
        // The firmware places the FDT 8-byte aligned; Stage-1 records <pa, totalsize>.
        if (posix_memalign(&fdt, 16384, (size_t)size + 16) != 0) return 2;
        pread(fd, fdt, (size_t)size, 0);
        close(fd);
        uint64_t pa = reinterpret_cast<uintptr_t>(fdt), sz = (uint64_t)size;
        if (const char *t = getenv("RECORDED_SIZE")) sz = strtoull(t, nullptr, 0);
        memcpy(g_fdt_range, &pa, 8);
        memcpy(g_fdt_range + 8, &sz, 8);
        g_have_range = true;
    } else if (getenv("EMPTY_RANGE")) {
        g_have_range = true;  // Stage-1 found no valid FDT in x0: zeros
    }
    bootdev::init();
    const auto &ports=bootdev::ports();
    for (auto *d=ports.targets;d;d=d->next) {
        if (!d->compatible[0] || !(d->spi ? ports.spiHz[d->address] : ports.i2cHz)) continue;
        printf("target %s %u %s hz=%u mode=%u\n", d->spi ? "spi" : "i2c",d->address,d->compatible,d->hz,d->mode);
    }
    printf("[harness] recorded=%d\n", bootdev::has_recorded_root() ? 1 : 0);
    char label[80] = {};
    if (OSDictionary *m = bootdev::copy_root_media_matching(label, sizeof label)) {
        (void)m;
        printf("[harness] keystore matching label %s\n", label);
    }
    for (int i = 2; i < argc; ++i) {
        char guid[40] = {};
        int apfs = 0;
        if (sscanf(argv[i], "sd:%d:%39s", &apfs, guid) != 2) return 2;
        // One 128-byte GPT entry: APFS type (or a FAT type) and the unique partition GUID.
        uint8_t entry[128] = {};
        uuid_t type, uniq;
        uuid_parse(apfs ? "7C3457EF-0000-11AA-AA11-00306543ECAC" : "EBD0A0A2-B9E5-4433-87C0-68B6B72699C7", type);
        if (strcmp(guid, "-")) uuid_parse(guid, uniq); else uuid_generate(uniq);
        static const int order[16] = {3, 2, 1, 0, 5, 4, 7, 6, 8, 9, 10, 11, 12, 13, 14, 15};
        for (int k = 0; k < 16; ++k) { entry[k] = type[order[k]]; entry[16 + k] = uniq[order[k]]; }
        const bool holds = bootdev::entry_is_recorded_root(entry);
        const bool early = bootdev::publish_sd_before_root(apfs != 0, holds);
        printf("[harness] %s -> %s\n", argv[i], early ? "EARLY" : "DEFERRED");
    }
    free(fdt);
    return 0;
}
