/* Startup drive selection for Raspberry Pi 5. See boot_device.hpp for the design. */

#include "boot_device.hpp"
#include "hdmi_dma_route.hpp"
#include "partition_map.hpp"
#include "identity_guard.hpp"
#include "cooling.hpp"
#include "led_tree.hpp"
#include "port.hpp"
#include "supply_tree.hpp"
#include "sd_tree.hpp"
#include "header_config.hpp"
#include "rp1_interrupts.hpp"
#include "dwc3_tree.hpp"
#include "console.hpp"
#include "pcie.hpp"
namespace pectin::hevc { uint32_t identity_valid=0u; }

#include "vma2_kpi.hpp"

namespace pectin::bootdev {

namespace {

inline constexpr uint32_t kFdtMagic = 0xd00dfeedu;
inline constexpr uint32_t kFdtMaxSize = 0x100000u; /* Stage-1 records nothing larger */
inline constexpr uint32_t kFdtHeaderSize = 40u;
inline constexpr uint32_t kFdtBeginNode = 1u;
inline constexpr uint32_t kFdtEndNode = 2u;
inline constexpr uint32_t kFdtProp = 3u;
inline constexpr uint32_t kFdtNop = 4u;
inline constexpr uint32_t kFdtEnd = 9u;
inline constexpr uint32_t kMaxDepth = 16u;

/* Raspberry Pi BOOT_ORDER / /chosen/bootloader boot-mode codes. */
inline constexpr uint32_t kBootModeSd = 1u;
inline constexpr uint32_t kBootModeNetwork = 2u;
inline constexpr uint32_t kBootModeRpiboot = 3u;
inline constexpr uint32_t kBootModeUsbMsd = 4u;
inline constexpr uint32_t kBootModeNvme = 6u;
inline constexpr uint32_t kBootModeHttp = 7u;

/* GPT stores the first three GUID fields little-endian. */
inline constexpr uint8_t kGptByteOrder[16] = {3, 2, 1, 0, 5, 4, 7, 6, 8, 9, 10, 11, 12, 13, 14, 15};
inline constexpr char kPartUuidToken[] = "root=PARTUUID=";
inline constexpr char kOpenTimeoutToken[] = "watchdog.open_timeout=";

enum NodeKind : uint8_t { kOther = 0, kRoot, kChosen, kBootloader, kBootloaderUsb, kPower, kSoc, kHdmi0, kHdmi1, kAxi, kDma40, kEth,
    kPcie2, kRp1, kI2C1, kSpi0, kTarget };

struct HdmiAudioNode {
    char compatible[20];
    uint32_t dma_parent;
    uint32_t dma_request;
};

struct State {
    bool fdt_ok;
    fan::Config fan_config;
    led::Config act_led;
    bool usb_c_device, usb_c_host;
    bool dummy_audio;
    supply::Supply supply;
    sd::Queueing sd_queueing;
    header::Config ports;
    bool have_boot_mode;
    bool have_partition;
    bool have_rsts, have_power_reset;
    uint32_t rsts, power_reset;   /* PM_RSTS at boot, and why the power chip last reset */
    bool have_usb;
    uint32_t boot_mode;
    uint32_t partition;
    uint32_t usb_version;
    uint32_t usb_port;
    uint32_t usb_route;
    uint32_t usb_lun;
    bool recorded;          /* cmdline.txt named the startup partition */
    bool record_malformed;  /* a root=PARTUUID= token was present but not a GPT GUID */
    bool matching_installed;
    uint8_t canonical[16];  /* RFC 4122 byte order (uuid_parse) */
    uint8_t gpt[16];        /* GPT on-disk byte order */
    char text[37];          /* upper-case, as IOGUIDPartitionScheme publishes "UUID" */
    HdmiAudioNode hdmi[2];
    uint32_t dma40_phandle, dma40_cells, dma40_channel_mask;
    bool dma40_compatible;
    bool have_eth_mac;
    uint8_t eth_mac[6];
    uint32_t pcie1_speed;   /* max-link-speed on pcie@1000110000, 0 until the FDT is read */
    bool have_rtc_charge;
    uint32_t rtc_charge_uv;
    uint32_t watchdog_open_timeout;
};
State g{};

inline uint32_t be32(const uint8_t *p) noexcept {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

inline uint64_t le64(const uint8_t *p) noexcept {
    uint64_t v = 0;
    for (uint32_t i = 0; i < 8u; ++i) v |= static_cast<uint64_t>(p[i]) << (8u * i);
    return v;
}

bool str_eq(const char *a, const char *b) noexcept {
    while (*a && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

bool bytes_eq(const uint8_t *a, const uint8_t *b, size_t n) noexcept {
    for (size_t i = 0; i < n; ++i) {
        if (a[i] != b[i]) return false;
    }
    return true;
}

void copy_str(char *dst, size_t dst_len, const char *src) noexcept {
    if (!dst || dst_len == 0u) return;
    size_t i = 0;
    for (; src[i] && i + 1u < dst_len; ++i) dst[i] = src[i];
    dst[i] = '\0';
}

void format_uuid(const uint8_t (&c)[16], char (&out)[37]) noexcept {
    static constexpr char kHex[] = "0123456789ABCDEF";
    size_t o = 0;
    for (uint32_t i = 0; i < 16u; ++i) {
        if (i == 4u || i == 6u || i == 8u || i == 10u) out[o++] = '-';
        out[o++] = kHex[c[i] >> 4];
        out[o++] = kHex[c[i] & 0xFu];
    }
    out[o] = '\0';
}

const char *boot_mode_name(uint32_t mode) noexcept {
    switch (mode) {
        case kBootModeSd: return "SD card";
        case kBootModeNetwork: return "network";
        case kBootModeRpiboot: return "RPIBOOT";
        case kBootModeUsbMsd: return "USB mass storage";
        case kBootModeNvme: return "NVMe";
        case kBootModeHttp: return "HTTP";
        default: return "unknown";
    }
}

/* A value that isn't a 32-bit number changes nothing. */
void parse_open_timeout(const uint8_t *s, uint32_t len) noexcept {
    uint64_t seconds = 0;
    for (uint32_t i = 0; i < len; ++i) {
        if (s[i] < '0' || s[i] > '9') return;
        seconds = seconds * 10u + (s[i] - '0');
        if (seconds > UINT32_MAX) return;
    }
    if (len) g.watchdog_open_timeout = static_cast<uint32_t>(seconds);
}

/* cmdline.txt reaches /chosen "bootargs" (the firmware may prepend its own arguments). Like
 * Linux, the last token of a kind wins. */
void parse_bootargs(const uint8_t *s, uint32_t len) noexcept {
    constexpr uint32_t kTokLen = sizeof(kPartUuidToken) - 1u;
    uint32_t i = 0;
    while (i < len && s[i]) {
        while (i < len && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r')) ++i;
        const uint32_t start = i;
        while (i < len && s[i] && s[i] != ' ' && s[i] != '\t' && s[i] != '\n' && s[i] != '\r') ++i;
        const uint32_t tok_len = i - start;
        constexpr uint32_t kTimeoutLen = sizeof(kOpenTimeoutToken) - 1u;
        if (tok_len >= kTimeoutLen &&
            bytes_eq(s + start, reinterpret_cast<const uint8_t *>(kOpenTimeoutToken), kTimeoutLen)) {
            parse_open_timeout(s + start + kTimeoutLen, tok_len - kTimeoutLen);
            continue;
        }
        if (tok_len < kTokLen || !bytes_eq(s + start, reinterpret_cast<const uint8_t *>(kPartUuidToken), kTokLen)) {
            continue;
        }
        char value[40]{};
        const uint32_t vlen = tok_len - kTokLen;
        uint8_t canonical[16]{};
        bool ok = (vlen == 36u);
        if (ok) {
            mem_copy(value, s + start + kTokLen, vlen);
            ok = kpi_uuid_parse(value, canonical) == 0;
        }
        if (ok) {
            bool zero = true;
            for (uint8_t b : canonical) zero = zero && b == 0u;
            ok = !zero;
        }
        if (!ok) {
            g.recorded = false;
            g.record_malformed = true;
            continue;
        }
        g.recorded = true;
        g.record_malformed = false;
        mem_copy(g.canonical, canonical, sizeof(canonical));
    }
    if (g.recorded) {
        for (uint32_t k = 0; k < 16u; ++k) g.gpt[k] = g.canonical[kGptByteOrder[k]];
        format_uuid(g.canonical, g.text);
    }
}

void take_hdmi_prop(uint32_t port, const char *name, const uint8_t *val, uint32_t len) noexcept {
    HdmiAudioNode &node = g.hdmi[port];
    constexpr char expected[][20] = {"brcm,bcm2712-hdmi0", "brcm,bcm2712-hdmi1"};
    constexpr size_t compatible_len = sizeof("brcm,bcm2712-hdmi0");
    if (str_eq(name, "compatible") && len >= compatible_len &&
        bytes_eq(val, reinterpret_cast<const uint8_t *>(expected[port]), compatible_len)) {
        mem_copy(node.compatible, val, compatible_len);
    } else if (str_eq(name, "dmas") && len == 8u) {
        node.dma_parent = be32(val);
        node.dma_request = be32(val + 4);
    }
}

void take_dma40_prop(const char *name, const uint8_t *val, uint32_t len) noexcept {
    constexpr char expected[] = "brcm,bcm2712-dma";
    if (str_eq(name, "compatible") && len >= sizeof(expected)) {
        g.dma40_compatible = bytes_eq(val, reinterpret_cast<const uint8_t *>(expected), sizeof(expected));
    } else if (len == 4u) {
        if (str_eq(name, "phandle")) g.dma40_phandle = be32(val);
        else if (str_eq(name, "#dma-cells")) g.dma40_cells = be32(val);
        else if (str_eq(name, "brcm,dma-channel-mask")) g.dma40_channel_mask = be32(val);
    }
}

void take_prop(NodeKind kind, const char *name, const uint8_t *val, uint32_t len) noexcept {
    const bool u32 = (len == 4u);
    if (kind == kChosen && str_eq(name, "bootargs")) {
        parse_bootargs(val, len);
    } else if (kind == kBootloader && u32 && str_eq(name, "boot-mode")) {
        g.boot_mode = be32(val);
        g.have_boot_mode = true;
    } else if (kind == kBootloader && u32 && str_eq(name, "partition")) {
        g.partition = be32(val);
        g.have_partition = true;
    } else if (kind == kBootloader && u32 && (str_eq(name, "rsts") || str_eq(name, "pm_rsts"))) {
        g.rsts = be32(val);
        g.have_rsts = true;
    } else if (kind == kPower && u32 && str_eq(name, "power_reset")) {
        g.power_reset = be32(val);
        g.have_power_reset = true;
    } else if (kind == kBootloaderUsb && u32) {
        g.have_usb = true;
        if (str_eq(name, "usb-version")) g.usb_version = be32(val);
        else if (str_eq(name, "root-hub-port-number")) g.usb_port = be32(val);
        else if (str_eq(name, "route-string")) g.usb_route = be32(val);
        else if (str_eq(name, "lun")) g.usb_lun = be32(val);
    } else if (kind == kHdmi0 || kind == kHdmi1) {
        take_hdmi_prop(kind == kHdmi1 ? 1u : 0u, name, val, len);
    } else if (kind == kDma40) {
        take_dma40_prop(name, val, len);
    } else if (kind == kEth && len == 6u && (str_eq(name, "local-mac-address") || str_eq(name, "mac-address"))) {
        if ((val[0] & 1u) == 0u && (val[0] | val[1] | val[2] | val[3] | val[4] | val[5]) != 0u) {
            mem_copy(g.eth_mac, val, sizeof(g.eth_mac));
            g.have_eth_mac = true;
        }
    }
}

/* Bounds-checked walk of a flattened device tree (devicetree.org spec v17). */
const char *walk_fdt(const uint8_t *b, uint32_t size,header::Target *&targets) noexcept {
    header::Declaration target{};
    if (size < kFdtHeaderSize || be32(b) != kFdtMagic) return "bad FDT magic";
    const uint32_t total = be32(b + 4);
    const uint32_t off_struct = be32(b + 8);
    const uint32_t off_strings = be32(b + 12);
    const uint32_t version = be32(b + 20);
    const uint32_t size_strings = be32(b + 32);
    const uint32_t size_struct = be32(b + 36);
    if (total > size || version < 17u) return "unsupported FDT header";
    if (off_struct > total || size_struct > total - off_struct || off_strings > total ||
        size_strings > total - off_strings || (off_struct & 3u) != 0u) {
        return "FDT blocks out of range";
    }
    const uint8_t *strings = b + off_strings;
    const uint8_t *p = b + off_struct;
    const uint8_t *end = p + size_struct;
    NodeKind kinds[kMaxDepth]{};
    uint32_t depth = 0;
    while (p + 4 <= end) {
        const uint32_t tok = be32(p);
        p += 4;
        if (tok == kFdtBeginNode) {
            const uint8_t *name = p;
            while (p < end && *p) ++p;
            if (p >= end) return "unterminated FDT node name";
            const uint32_t name_len = static_cast<uint32_t>(p - name);
            p = name + ((name_len + 1u + 3u) & ~3u);
            if (depth >= kMaxDepth) return "FDT nesting too deep";
            const NodeKind parent = depth ? kinds[depth - 1u] : kOther;
            NodeKind kind = kOther;
            const char *n = reinterpret_cast<const char *>(name);
            if (depth == 0u) kind = kRoot;
            else if (parent == kRoot && str_eq(n, "chosen")) kind = kChosen;
            else if (parent == kChosen && str_eq(n, "bootloader")) kind = kBootloader;
            else if (parent == kBootloader && str_eq(n, "usb")) kind = kBootloaderUsb;
            else if (parent == kChosen && str_eq(n, "power")) kind = kPower;
            else if (parent == kRoot && str_eq(n, "soc@107c000000")) kind = kSoc;
            else if (parent == kSoc && str_eq(n, "hdmi@7c701400")) kind = kHdmi0;
            else if (parent == kSoc && str_eq(n, "hdmi@7c706400")) kind = kHdmi1;
            else if (parent == kRoot && str_eq(n, "axi")) kind = kAxi;
            else if (parent == kAxi && str_eq(n, "dma@10600")) kind = kDma40;
            else if (parent==kAxi && str_eq(n,"pcie@1000120000")) kind=kPcie2;
            else if (parent==kPcie2 && str_eq(n,"rp1")) kind=kRp1;
            else if (parent==kRp1 && str_eq(n,"i2c@74000")) kind=kI2C1;
            else if (parent==kRp1 && str_eq(n,"spi@50000")) kind=kSpi0;
            else if (parent==kI2C1 || parent==kSpi0) {
                kind=kTarget;
                target={};
            }
            else if (str_eq(n, "ethernet@100000")) kind = kEth;
            kinds[depth++] = kind;
        } else if (tok == kFdtEndNode) {
            if (depth == 0u) return "unbalanced FDT node end";
            --depth;
            if (depth && kinds[depth]==kTarget) {
                header::Target item{};
                if (!target.decode(kinds[depth-1]==kSpi0,item)) continue;
                auto *prev=targets;
                while (prev && (prev->address!=item.address || prev->spi!=item.spi)) prev=prev->next;
                if (prev) {
                    prev->compatible[0]=0;
                    prev->hz=0;
                    continue;
                }
                auto *d=static_cast<header::Target *>(kpi_IOMallocData(sizeof(item)));
                if (!d) continue;
                item.next=targets;
                *d=item;
                targets=d;
            }
        } else if (tok == kFdtProp) {
            if (p + 8 > end) return "truncated FDT property";
            const uint32_t len = be32(p);
            const uint32_t nameoff = be32(p + 4);
            p += 8;
            if (len > static_cast<uint32_t>(end - p)) return "FDT property runs past the block";
            if (nameoff >= size_strings) return "FDT property name out of range";
            const uint8_t *nm = strings + nameoff;
            const uint8_t *nm_end = strings + size_strings;
            const uint8_t *q = nm;
            while (q < nm_end && *q) ++q;
            if (q >= nm_end) return "unterminated FDT property name";
            const auto *key=reinterpret_cast<const char *>(nm);
            if (depth && kinds[depth-1]==kTarget) {
                if (str_eq(key,"compatible")) target.compatible={p,len};
                else if (str_eq(key,"reg")) target.reg={p,len};
                else if (str_eq(key,"status")) target.status={p,len};
                else if (str_eq(key,"spi-max-frequency")) target.frequency={p,len};
                else if (str_eq(key,"spi-cpha")) target.phase=true;
                else if (str_eq(key,"spi-cpol")) target.polarity=true;
                else if (str_eq(key,"spi-cs-high") || str_eq(key,"spi-3wire") ||
                         str_eq(key,"spi-lsb-first")) target.unsupported=true;
            } else if (depth) take_prop(kinds[depth-1],key,p,len);
            p += (len + 3u) & ~3u;
        } else if (tok == kFdtNop) {
            continue;
        } else if (tok == kFdtEnd) {
            return depth == 0u ? nullptr : "FDT ends inside a node";
        } else {
            return "unknown FDT token";
        }
    }
    return "FDT has no end token";
}

/* Copies the firmware FDT (recorded by Stage-1) into kernel memory and parses it. The FDT lies
 * below the EL2 stub in DRAM that XNU never manages (Stage-1 checks this), so nothing has
 * overwritten it; it is read through an uncached mapping with aligned 32-bit loads. */
const char *copy_firmware_fdt(uint8_t *&copy, uint32_t &length) noexcept {
    IORegistryEntry *chosen = kpi_IOBSDRegistryEntryForDeviceTree("/chosen");
    if (!chosen) return "IODeviceTree:/chosen not found";
    OSObject *prop = kpi_IORegistryEntry_copyProperty(chosen, "firmware-fdt");
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(chosen));
    if (!prop) return "no /chosen firmware-fdt (kernel image packed without the Stage-1 FDT handover)";
    const char *why = nullptr;
    uint64_t pa = 0, size = 0;
    if (!kpi_OSMetaClassBase_metaCast(prop, "OSData")) {
        why = "/chosen firmware-fdt is not data";
    } else {
        const auto *data = reinterpret_cast<const OSData *>(prop);
        const auto *bytes = static_cast<const uint8_t *>(kpi_OSData_getBytesNoCopy(data));
        if (!bytes || kpi_OSData_getLength(data) != 16u) {
            why = "/chosen firmware-fdt has the wrong size";
        } else {
            pa = le64(bytes);
            size = le64(bytes + 8);
        }
    }
    kpi_OSObject_release(prop);
    if (why) return why;
    if (pa == 0u) return "the firmware handed over no valid FDT in x0 (Stage-1 left firmware-fdt empty)";
    if ((pa & 7u) != 0u || size < kFdtHeaderSize || size > kFdtMaxSize) return "firmware-fdt range is invalid";

    const uint64_t page_base = pa & ~(static_cast<uint64_t>(kHostPageSize) - 1u);
    const uint64_t offset = pa - page_base;
    const uint64_t map_len = (offset + size + kHostPageSize - 1u) & ~(static_cast<uint64_t>(kHostPageSize) - 1u);
    // A temporary IOKit mapping of the firmware's pages, gone again once the copy is taken.
    auto *memory = kpi_IOMemoryDescriptor_withPhysicalAddress(page_base, map_len, kIODirectionIn);
    auto *map = memory ? kpi_IOMemoryDescriptor_map(memory, 0u) : nullptr;
    const uintptr_t va = map ? kpi_IOMemoryMap_getVirtualAddress(map) : 0u;
    const auto unmap = [&] {
        if (map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(map));
        if (memory) kpi_OSObject_release(reinterpret_cast<const OSObject *>(memory));
    };
    if (!va) {
        unmap();
        return "could not map the firmware FDT";
    }
    const uint32_t words = static_cast<uint32_t>((size + 3u) / 4u);
    copy = static_cast<uint8_t *>(kpi_IOMallocData(static_cast<size_t>(words) * 4u));
    if (!copy) {
        unmap();
        return "out of memory copying the firmware FDT";
    }
    const auto *src = reinterpret_cast<const volatile uint32_t *>(va + offset);
    for (uint32_t i = 0; i < words; ++i) {
        const uint32_t w = src[i];
        mem_copy(copy + 4u * i, &w, 4u);
    }
    __asm__ volatile("dmb ld" ::: "memory");
    unmap();
    length = static_cast<uint32_t>(size);
    return nullptr;
}

void release_firmware_fdt(uint8_t *copy, uint32_t size) noexcept {
    kpi_IOFreeData(copy, (size + 3u) & ~3u);
}

const char *read_firmware_fdt() noexcept {
    uint8_t *copy;
    uint32_t size;
    const char *why = copy_firmware_fdt(copy, size);
    if (why) return why;
    header::Target *targets=nullptr;
    why = walk_fdt(copy,size,targets);
    if (!why) {
        const firmware::Tree tree{copy, static_cast<uint32_t>(size)};
        g.fan_config=fan::discover(tree);
        g.act_led = led::discover(tree);
        g.usb_c_device = usb::port::enabled(tree);
        g.usb_c_host = usb::port::host(tree);
        g.dummy_audio = firmware::loads(tree.get("/chosen", "bootargs"), "snd_dummy");
        g.supply = supply::read(tree);
        g.sd_queueing = sd::discover(tree);
        const auto speed = tree.get("/axi/pcie@1000110000", "max-link-speed");
        g.pcie1_speed = platform::pcie::link_speed_limit(speed.bytes, speed.size);
        constexpr auto rtc = "/soc@107c000000/rpi_rtc";
        const auto charge = tree.get(rtc, "trickle-charge-microvolt");
        g.have_rtc_charge = charge.size == 4 && firmware::text(tree.get(rtc, "compatible"), "raspberrypi,rpi-rtc");
        if (g.have_rtc_charge) g.rtc_charge_uv = firmware::load_be32(charge.bytes);
        g.ports=header::discover(tree,console::select(tree)==console::Route::header,targets);
    }
    if (!g.ports.valid) while (targets) {
        auto *d=targets;
        targets=d->next;
        kpi_IOFreeData(d,sizeof(*d));
    }
    uint32_t probe = 1u;
    (void)kpi_PE_parse_boot_argn("pi5_hevc_probe", &probe, sizeof(probe));
    if (!why && probe != 0u) {
        const uint32_t mask = hevc::Tree{copy, static_cast<uint32_t>(size)}.observe();
        const hevc::Tree tree{copy, static_cast<uint32_t>(size)};
        uint32_t reason=0;
        char desc[40]; desc[0]=0;
        const auto valid=mask==4095u && hevc::identity_tree(tree,&reason,desc);
        if (auto *pe=kpi_IOService_getPlatform(); pe && desc[0])
            kpi_IORegistryEntry_setPropStr(pe,"Pi5HEVCSibling",desc);
        if (auto *pe=kpi_IOService_getPlatform())
            kpi_IORegistryEntry_setPropU64(pe,"Pi5HEVCReason",reason,32u);
        __atomic_store_n(&hevc::identity_valid, valid ? 1u : 0u, __ATOMIC_RELEASE);
        if (auto *pe=kpi_IOService_getPlatform())
            kpi_IORegistryEntry_setPropU64(pe,"Pi5HEVCTreeOK",valid ? 1u : 0u,32u);
        klog("[pectin:hevc] fdt=0x%x domain=%u reset=%u pisp-share=%u power/owner unknown\n",
             mask, (mask >> 12) & 1u, (mask >> 13) & 1u, (mask >> 9) & 1u);
        if (auto *pe = kpi_IOService_getPlatform())
            kpi_IORegistryEntry_setPropU64(pe, "Pi5HEVCFDTMask", mask, 32u);
    }
    release_firmware_fdt(copy, size);
    if (!why) g.fdt_ok = true;
    return why;
}

bool install_root_matching() noexcept {
    IORegistryEntry *chosen = kpi_IOBSDRegistryEntryForDeviceTree("/chosen");
    if (!chosen) return false;
    OSObject *existing = kpi_IORegistryEntry_copyProperty(chosen, "root-matching");
    OSObject *boot_uuid = kpi_IORegistryEntry_copyProperty(chosen, "boot-uuid");
    bool ok = false;
    if (existing || boot_uuid) {
        klog("[pectin:boot] /chosen already selects root (%s); the recorded partition is not installed\n",
             existing ? "root-matching" : "boot-uuid");
    } else {
        /* XNU IOFindBSDRoot: OSUnserializeXML(/chosen "root-matching") before rd= / boot-uuid. */
        char xml[256];
        size_t n = 0;
        auto put = [&](const char *s) noexcept {
            while (*s && n + 1u < sizeof(xml)) xml[n++] = *s++;
        };
        put("<dict><key>IOProviderClass</key><string>IOMedia</string>"
            "<key>IOPropertyMatch</key><dict><key>UUID</key><string>");
        put(g.text);
        put("</string></dict></dict>");
        xml[n] = '\0';
        if (OSData *data = kpi_OSData_withBytes(xml, static_cast<unsigned int>(n + 1u))) {
            ok = kpi_IORegistryEntry_setPropObj(chosen, "root-matching", reinterpret_cast<OSObject *>(data));
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(data));
        }
    }
    if (existing) kpi_OSObject_release(existing);
    if (boot_uuid) kpi_OSObject_release(boot_uuid);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(chosen));
    return ok;
}

}  // namespace

const char *hdmi_audio_route(uint32_t port, uint32_t &dma_request) noexcept {
    if (port >= 2 || !g.fdt_ok || !g.dma40_compatible || g.dma40_cells != 1 ||
        !hdmi_dma::available(g.dma40_channel_mask)) return nullptr;
    const HdmiAudioNode &node = g.hdmi[port];
    if (!node.compatible[0] || !node.dma_parent || node.dma_parent != g.dma40_phandle ||
        (node.dma_request & 31u) == 0) return nullptr;
    dma_request = node.dma_request;
    return node.compatible;
}

// PCI matching can precede bootdev::init. Read the bounded firmware copy
// without touching the root selection state or waiting for BSD discovery.
unsigned usb_interrupts(xhci::host::Tuning (&tuning)[2]) noexcept {
    uint8_t *copy;
    uint32_t size;
    if (copy_firmware_fdt(copy, size)) return 0;
    const firmware::Tree tree{copy, size};
    const auto mask = rp1::usbInterrupts(tree);
    for (unsigned i = 0; i < 2; ++i) tuning[i] = xhci::tuning(tree, rp1::usbNodes[i]);
    release_firmware_fdt(copy, size);
    return mask;
}

bool pcie1_msi() noexcept {
    uint8_t *copy;
    uint32_t size;
    if (copy_firmware_fdt(copy, size)) return false;
    const bool wired = rp1::pcie1Msi({copy, size});
    release_firmware_fdt(copy, size);
    return wired;
}

bool ethernet_interrupt() noexcept {
    uint8_t *copy;
    uint32_t size;
    if (copy_firmware_fdt(copy, size)) return false;
    const bool wired = rp1::ethInterrupt({copy, size});
    release_firmware_fdt(copy, size);
    return wired;
}

const header::Config &ports() noexcept { return g.ports; }

uint32_t pcie1_link_speed() noexcept {
    return g.pcie1_speed ? g.pcie1_speed : platform::pcie::default_link_speed;
}

const fan::Config &cooling() noexcept { return g.fan_config; }

const led::Config &activity_led() noexcept { return g.act_led; }

bool usb_c_device() noexcept { return g.usb_c_device; }
bool usb_c_host() noexcept { return g.usb_c_host; }
bool dummy_audio() noexcept { return g.dummy_audio; }

const supply::Supply &power_supply() noexcept { return g.supply; }

sd::Queueing sd_queueing() noexcept { return g.sd_queueing; }

bool rtc_charge_microvolts(uint32_t &microvolts) noexcept {
    if (!g.have_rtc_charge) return false;
    microvolts = g.rtc_charge_uv;
    return true;
}

uint32_t watchdog_open_timeout() noexcept { return g.watchdog_open_timeout; }

bool ethernet_mac(uint8_t out_mac[6]) noexcept {
    if (!out_mac || !g.fdt_ok || !g.have_eth_mac) return false;
    mem_copy(out_mac, g.eth_mac, sizeof(g.eth_mac));
    return true;
}

void init() noexcept {
    mem_zero(&g, sizeof(g));
    const char *why = read_firmware_fdt();
    if (why) {
        klog("[pectin:boot] firmware device tree unavailable: %s\n", why);
    }
    if (auto *pe = kpi_IOService_getPlatform()) {
        if (g.have_rsts) kpi_IORegistryEntry_setPropU64(pe, "Pi5ResetStatus", g.rsts, 32u);
        if (g.have_power_reset) kpi_IORegistryEntry_setPropU64(pe, "Pi5PowerReset", g.power_reset, 32u);
    }
    klog("[pectin:boot] last reset: PM_RSTS=0x%x (%s) power_reset=0x%x (%s)\n", g.rsts,
         g.have_rsts ? "from firmware" : "not given", g.power_reset, g.have_power_reset ? "from firmware" : "not given");
    if (g.have_boot_mode) {
        klog("[pectin:boot] firmware booted from %s (boot-mode %u), boot partition %u\n",
             boot_mode_name(g.boot_mode), g.boot_mode, g.have_partition ? g.partition : 0u);
    } else if (g.fdt_ok) {
        klog("[pectin:boot] firmware device tree has no /chosen/bootloader boot-mode\n");
    }
    if (g.have_usb) {
        klog("[pectin:boot] firmware USB boot device: usb-version %u, root-hub-port %u, route 0x%x, lun %u\n",
             g.usb_version, g.usb_port, g.usb_route, g.usb_lun);
    }
    if (g.record_malformed) {
        klog("[pectin:boot] cmdline.txt root=PARTUUID= is not a GPT partition GUID; ignored\n");
    }
    if (g.recorded) {
        g.matching_installed = install_root_matching();
        klog("[pectin:boot] startup partition recorded on the boot partition: PARTUUID=%s -> %s\n", g.text,
             g.matching_installed ? "root-matching installed (rd= is not used)" : "NOT installed");
        if (!g.matching_installed) g.recorded = false;
    } else {
        klog("[pectin:boot] no startup partition recorded, using rd=\n");
    }
}

bool has_recorded_root() noexcept { return g.recorded; }
bool booted_from_sd() noexcept { return g.have_boot_mode && g.boot_mode == kBootModeSd; }
bool booted_from_usb() noexcept { return g.have_boot_mode && g.boot_mode == kBootModeUsbMsd; }

bool entry_is_recorded_root(const uint8_t *e) noexcept {
    return g.recorded && storage::gpt::apfs(e) && bytes_eq(e + 16, g.gpt, 16u);
}

bool publish_sd_before_root(bool has_apfs, bool holds_recorded_root) noexcept {
    if (g.have_boot_mode && (g.boot_mode == kBootModeUsbMsd || g.boot_mode == kBootModeNvme)) return false;
    return g.recorded ? holds_recorded_root : has_apfs;
}

OSDictionary *copy_root_media_matching(char *label, size_t label_len) noexcept {
    if (!g.recorded) return nullptr;
    OSDictionary *matching = kpi_IOService_serviceMatching("IOMedia", nullptr);
    OSDictionary *props = kpi_OSDictionary_withCapacity(1u);
    OSObject *uuid = kpi_OSString_withCString(g.text);
    const bool ok = matching && props && uuid && kpi_OSDictionary_setObject(props, "UUID", uuid) &&
                    kpi_OSDictionary_setObject(matching, "IOPropertyMatch", reinterpret_cast<const OSObject *>(props));
    if (uuid) kpi_OSObject_release(uuid);
    if (props) kpi_OSObject_release(reinterpret_cast<const OSObject *>(props));
    if (!ok) {
        if (matching) kpi_OSObject_release(reinterpret_cast<const OSObject *>(matching));
        return nullptr;
    }
    if (label && label_len) {
        copy_str(label, label_len, "PARTUUID=");
        size_t used = 0;
        while (used < label_len && label[used]) ++used;
        if (used < label_len) copy_str(label + used, label_len - used, g.text);
    }
    return matching;
}

uint64_t root_resolved(const char *root_name) noexcept {
    if (!root_name || !root_name[0]) return 0u;
    OSDictionary *matching = kpi_IOBSDNameMatching(root_name);
    if (!matching) return 0u;
    IORegistryEntry *media = nullptr;
    if (OSObject *iterator = kpi_IOService_getMatchingServices(matching)) {
        if (void *collection = kpi_OSMetaClassBase_metaCast(iterator, "OSCollectionIterator")) {
            if (OSObject *entry = kpi_OSCollectionIterator_getNextObject(collection)) {
                kpi_OSObject_retain(entry);
                media = reinterpret_cast<IORegistryEntry *>(entry);
            }
        }
        kpi_OSObject_release(iterator);
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(matching));
    if (!media) {
        klog("[pectin:boot] BSD root %s: no IOMedia found\n", root_name);
        return 0u;
    }
    const uint64_t id = kpi_IORegistryEntry_getRegistryEntryID(media);
    uint8_t canonical[16]{};
    bool have_uuid = false;
    if (OSObject *prop = kpi_IORegistryEntry_copyProperty(media, "UUID")) {
        if (void *str = kpi_OSMetaClassBase_metaCast(prop, "OSString")) {
            const char *text = kpi_OSString_getCStringNoCopy(str);
            have_uuid = text && kpi_uuid_parse(text, canonical) == 0;
        }
        kpi_OSObject_release(prop);
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(media));
    char text[37] = "none";
    if (have_uuid) format_uuid(canonical, text);
    if (!g.recorded) {
        klog("[pectin:boot] BSD root %s (PARTUUID=%s) selected by rd=\n", root_name, text);
    } else if (have_uuid && bytes_eq(canonical, g.canonical, 16u)) {
        klog("[pectin:boot] BSD root %s is the recorded startup partition PARTUUID=%s\n", root_name, text);
    } else {
        klog("[pectin:boot] ERROR: BSD root %s (PARTUUID=%s) is not the recorded startup partition %s\n",
             root_name, text, g.text);
    }
    return id;
}

namespace {

/* Copies an OSString property; false if absent or too long. */
bool string_property(const IORegistryEntry *entry, const char *key, char *out, size_t cap) noexcept {
    OSObject *prop = kpi_IORegistryEntry_copyProperty(entry, key);
    if (!prop) return false;
    bool ok = false;
    if (void *str = kpi_OSMetaClassBase_metaCast(prop, "OSString")) {
        if (const char *text = kpi_OSString_getCStringNoCopy(str)) {
            size_t n = 0;
            while (n + 1u < cap && text[n]) { out[n] = text[n]; ++n; }
            out[n] = '\0';
            ok = n && !text[n];
        }
    }
    kpi_OSObject_release(prop);
    return ok;
}

/* True if the volume lies below the IOMedia that became root (volume, container, APFS media,
 * container scheme, partition). */
bool below_root(const IORegistryEntry *volume, uint64_t root_id) noexcept {
    IORegistryEntry *entry = kpi_IORegistryEntry_copyParentEntry(volume, kpi_gIOServicePlane);
    for (unsigned int depth = 0; entry && depth < 8u; ++depth) {
        if (kpi_IORegistryEntry_getRegistryEntryID(entry) == root_id) {
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
            return true;
        }
        IORegistryEntry *parent = kpi_IORegistryEntry_copyParentEntry(entry, kpi_gIOServicePlane);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        entry = parent;
    }
    if (entry) kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
    return false;
}

/* The startup volume is the first one on the root partition that APFS mounts with a volume group:
 * "VolGroupMntFromName" appears on it ("/dev/disk5s1") when it is mounted. */
bool mounted_group(uint64_t root_id, char (&out)[37]) noexcept {
    OSDictionary *matching = kpi_IOService_serviceMatching("AppleAPFSVolume", nullptr);
    if (!matching) return false;
    bool found = false;
    if (OSObject *iterator = kpi_IOService_getMatchingServices(matching)) {
        if (void *collection = kpi_OSMetaClassBase_metaCast(iterator, "OSCollectionIterator")) {
            while (OSObject *entry = found ? nullptr : kpi_OSCollectionIterator_getNextObject(collection)) {
                const auto *volume = reinterpret_cast<const IORegistryEntry *>(entry);
                char from[40], text[40];
                uint8_t id[16]{}, any = 0;
                if (!string_property(volume, "VolGroupMntFromName", from, sizeof(from)) ||
                    !string_property(volume, "VolGroupUUID", text, sizeof(text)) ||
                    !below_root(volume, root_id) || kpi_uuid_parse(text, id) != 0) continue;
                for (uint8_t b : id) any |= b;
                if (!any) continue;
                format_uuid(id, out);
                found = true;
            }
        }
        kpi_OSObject_release(iterator);
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(matching));
    return found;
}

void boot_uuid_thread(void *arg) noexcept {
    const uint64_t root_id = reinterpret_cast<uintptr_t>(arg);
    char text[37]{};
    bool ok = false;
    unsigned int tries = 0;
    while (tries < 600u && !(ok = mounted_group(root_id, text))) { ++tries; kpi_IOSleep(100u); }
    IORegistryEntry *chosen = ok ? kpi_IOBSDRegistryEntryForDeviceTree("/chosen") : nullptr;
    if (chosen) {
        if (OSObject *existing = kpi_IORegistryEntry_copyProperty(chosen, "boot-uuid")) {
            kpi_OSObject_release(existing);
            klog("[pectin:boot] /chosen boot-uuid already set; kept\n");
        } else if (OSData *data = kpi_OSData_withBytes(text, sizeof(text))) {
            const bool set = kpi_IORegistryEntry_setPropObj(chosen, "boot-uuid", reinterpret_cast<OSObject *>(data));
            kpi_OSObject_release(reinterpret_cast<const OSObject *>(data));
            klog("[pectin:boot] /chosen boot-uuid=%s (startup volume group) %s\n", text, set ? "set" : "NOT set");
        }
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(chosen));
    } else {
        klog("[pectin:boot] no mounted volume group after %u ms; kern.bootuuid stays empty\n", tries * 100u);
    }
    kpi_IOExitThread();
}

}  // namespace

void publish_boot_uuid(uint64_t root_id) noexcept {
    if (!root_id) return;
    if (!kpi_IOCreateThread(boot_uuid_thread, reinterpret_cast<void *>(static_cast<uintptr_t>(root_id)))) klog("[pectin:boot] boot-uuid thread NOT started\n");
}

}  // namespace pectin::bootdev
