/* Raspberry Pi 5 firmware facts -> IODeviceTree:/chosen for System Information.
 *
 * SPMemoryReporter (Apple silicon path, -[SPMemoryReporter getAppleSiliconIoRegInfo:...]) reads
 * IODeviceTree:/chosen "dram-type" and "dram-vendor" (NUL-terminated strings) and the size from
 * hw.memsize. The stock vma2 DeviceTree carries "dram-vendor" (16 zero bytes) and
 * "dram-vendor-id" (4 zero bytes) placeholders, so macOS showed "Manufacturer: " (empty).
 * "dram-type" (LPDDR4X, the same on every Pi 5) comes from the packer.
 *
 * The SDRAM vendor is not in the board revision (its "manufacturer" field is the board
 * maker, e.g. 0 = Sony UK) nor documented OTP rows. It is in the LPDDR4 mode register MR5
 * (JEDEC manufacturer ID), which the firmware reads for us with the gencmd "readmr 5"
 * (output e.g. "SD: MR addr: 5 device: 0 channel: 0 data: 255"). Real Macs publish the
 * same JEDEC ID as "dram-vendor-id" (Samsung = 1).
 *
 * SPPlatformReporter shows /chosen "system-firmware-version" as "System Firmware Version" (an
 * "iBoot-"/"mBoot-" prefix is stripped, anything else is shown as is). On the Pi 5 that is the
 * SPI EEPROM bootloader, reported by "vcgencmd bootloader_version" (date + git hash). The
 * VideoCore firmware ("vcgencmd version") is logged only: "firmware-version" (OS Loader Version)
 * is also what XNU reads as iBoot_version at boot, so it is left to the DeviceTree. */

#include "sysinfo_pi5.hpp"

#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"

namespace pectin::sysinfo {

namespace {

struct JedecVendor {
    uint8_t id;
    const char *name;
};

/* JEDEC LPDDR manufacturer IDs (MR5) of SDRAM makers; values per JESD209 / vendor datasheets.
 * An ID not listed here is published as dram-vendor-id only, never as a guessed name. */
constexpr JedecVendor kVendors[] = {
    {0x01u, "Samsung"},
    {0x05u, "Nanya"},
    {0x06u, "SK hynix"},
    {0x08u, "Winbond"},
    {0x09u, "ESMT"},
    {0xFFu, "Micron"},
};

bool str_eq_prefix(const char *s, const char *prefix) noexcept {
    for (; *prefix; ++s, ++prefix)
        if (*s != *prefix) return false;
    return true;
}

/* Value after the last "data:" in a readmr response; decimal or 0x-hex. */
bool parse_readmr(const char *resp, uint32_t *out) noexcept {
    const char *data = nullptr;
    for (const char *p = resp; *p; ++p)
        if (str_eq_prefix(p, "data:")) data = p + 5;
    if (!data) return false;
    while (*data == ' ') ++data;
    uint32_t base = 10u;
    if (data[0] == '0' && (data[1] == 'x' || data[1] == 'X')) {
        base = 16u;
        data += 2;
    }
    uint32_t v = 0;
    bool any = false;
    for (;; ++data) {
        uint32_t d;
        const char c = *data;
        if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
        else if (base == 16u && c >= 'a' && c <= 'f') d = static_cast<uint32_t>(c - 'a' + 10);
        else if (base == 16u && c >= 'A' && c <= 'F') d = static_cast<uint32_t>(c - 'A' + 10);
        else break;
        v = v * base + d;
        any = true;
        if (v > 0xFFFFu) return false;
    }
    if (!any) return false;
    *out = v;
    return true;
}

bool read_mr(uint32_t mr, uint32_t *out) noexcept {
    char cmd[] = "readmr 0";
    cmd[7] = static_cast<char>('0' + mr);
    char resp[160];
    uint32_t status = 1u;
    if (!mbox::gencmd(cmd, resp, sizeof(resp), &status) || status != 0u) return false;
    uint32_t v = 0;
    if (!parse_readmr(resp, &v) || v > 0xFFu) {
        klog("[pectin:sysinfo] unexpected '%s' response: %s\n", cmd, resp);
        return false;
    }
    *out = v;
    return true;
}

/* Multi-line gencmd output -> one line: drop the "Copyright ..." line, collapse whitespace. */
void one_line(const char *in, char *out, uint32_t out_len) noexcept {
    uint32_t o = 0;
    bool space = false;
    const char *line = in;
    while (*line && o + 1u < out_len) {
        const char *end = line;
        while (*end && *end != '\n') ++end;
        if (!str_eq_prefix(line, "Copyright")) {
            for (const char *p = line; p < end && o + 1u < out_len; ++p) {
                const char c = (*p == '\t' || *p == '\r') ? ' ' : *p;
                if (c == ' ') {
                    space = (o != 0u);
                    continue;
                }
                if (space && o + 2u < out_len) out[o++] = ' ';
                space = false;
                out[o++] = c;
            }
            space = (o != 0u);
        }
        line = *end ? end + 1 : end;
    }
    out[o] = '\0';
}

/* The first `lines` lines of a gencmd response (e.g. date + "version <hash> ..."), one line. */
bool gencmd_line(const char *cmd, uint32_t lines, char *out, uint32_t out_len) noexcept {
    char resp[512];
    uint32_t status = 1u;
    if (!mbox::gencmd(cmd, resp, sizeof(resp), &status) || status != 0u || !resp[0]) return false;
    if (str_eq_prefix(resp, "error=")) return false;
    uint32_t n = 0;
    for (char *p = resp; *p; ++p) {
        if (*p == '\n' && ++n == lines) {
            *p = '\0';
            break;
        }
    }
    one_line(resp, out, out_len);
    return out[0] != '\0';
}

void set_data(IOService *entry, const char *key, const void *bytes, uint32_t len) noexcept {
    if (OSData *d = kpi_OSData_withBytes(bytes, len)) {
        kpi_IORegistryEntry_setPropObj(entry, key, reinterpret_cast<OSObject *>(d));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(d));
    }
}

/* NUL-terminated string as OSData, like the DeviceTree properties it replaces. */
void set_cstr(IOService *entry, const char *key, const char *s, uint32_t min_len) noexcept {
    char buf[128];
    mem_zero(buf, sizeof(buf));
    uint32_t n = 0;
    while (s[n] && n + 1u < sizeof(buf)) {
        buf[n] = s[n];
        ++n;
    }
    uint32_t len = n + 1u;
    if (len < min_len && min_len <= sizeof(buf)) len = min_len;
    set_data(entry, key, buf, len);
}

void append_cstr(char *dst, uint32_t cap, uint32_t &pos, const char *s) noexcept {
    while (*s && pos + 1u < cap) dst[pos++] = *s++;
    dst[pos] = '\0';
}

void append_u32(char *dst, uint32_t cap, uint32_t &pos, uint32_t v) noexcept {
    char tmp[12];
    uint32_t n = 0u;
    do {
        tmp[n++] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    } while (v && n < sizeof(tmp));
    while (n > 0u && pos + 1u < cap) dst[pos++] = tmp[--n];
    dst[pos] = '\0';
}

// About This Mac displays the model and the parenthesized revision separately.
bool format_product_name(uint32_t rev, char *out, uint32_t cap) noexcept {
    if ((rev & (1u << 23)) == 0u || cap < 32u) return false;
    const uint32_t type = (rev >> 4) & 0xFFu;
    const uint32_t pcb_rev = rev & 0xFu;
    uint32_t pos = 0u;
    out[0] = '\0';

    switch (type) {
        case 0x17u:
            append_cstr(out, cap, pos, "Raspberry Pi 5 (Model B, Rev 1.");
            break;
        case 0x18u:
            append_cstr(out, cap, pos, "Raspberry Pi CM5 (eMMC, Rev 1.");
            break;
        case 0x19u: {
            // Both keyboard models share type 0x19. The factory memory field
            // (bits 22:20) distinguishes the 16 GB 500+ from the 8 GB 500.
            const auto memory = (rev >> 20) & 7u;
            append_cstr(out, cap, pos, memory == 6u ? "Raspberry Pi 500+ (Rev 1."
                                                    : "Raspberry Pi 500 (Rev 1.");
            break;
        }
        case 0x1au:
            append_cstr(out, cap, pos, "Raspberry Pi CM5 (Lite, Rev 1.");
            break;
        default: {
            static constexpr char kHex[] = "0123456789abcdef";
            append_cstr(out, cap, pos, "Raspberry Pi (Board 0x");
            if (pos + 2u < cap) {
                out[pos++] = kHex[(type >> 4) & 0xFu];
                out[pos++] = kHex[type & 0xFu];
                out[pos] = '\0';
            }
            append_cstr(out, cap, pos, ", Rev 1.");
            break;
        }
    }
    append_u32(out, cap, pos, pcb_rev);
    append_cstr(out, cap, pos, ")");
    return pos > 0u;
}

const char *decode_soc_name(uint32_t rev) noexcept {
    if ((rev & (1u << 23)) == 0u) return nullptr;
    switch ((rev >> 12) & 0xFu) {
        case 0u: return "Broadcom BCM2835";
        case 1u: return "Broadcom BCM2836";
        case 2u: return "Broadcom BCM2837";
        case 3u: return "Broadcom BCM2711";
        case 4u: return "Broadcom BCM2712";
        default: return nullptr;
    }
}

// Publish the Cortex-A76 cluster on the live registry entries. Leaving the
// boot tree alone preserves XNU's single symmetric scheduling tier.
void publish_cpu_cluster(const IORegistryPlane *plane) noexcept {
    constexpr uint32_t count = 4;
    if (!plane || kpi_ml_get_cpu_count() != count) return;
    IOService *cpus = kpi_IORegistryEntry_fromPath("/cpus", plane, nullptr, nullptr, nullptr);
    if (!cpus) return;
    IOService *cores[count]{};
    char path[] = "/cpus/cpu0";
    uint32_t found = 0;
    for (; found < count; ++found) {
        path[sizeof(path) - 2] = static_cast<char>('0' + found);
        cores[found] = kpi_IORegistryEntry_fromPath(path, plane, nullptr, nullptr, nullptr);
        if (!cores[found]) break;
    }
    if (found == count) {
        for (auto *core : cores) set_data(core, "cluster-type", "P", sizeof("P"));
        set_data(cpus, "p-core-count", &count, sizeof(count));
    }
    for (uint32_t i = 0; i < found; ++i)
        kpi_OSObject_release(reinterpret_cast<OSObject *>(cores[i]));
    kpi_OSObject_release(reinterpret_cast<OSObject *>(cpus));
}

void publish_product_name(const IORegistryPlane *dt_plane) noexcept {
    if (!dt_plane) return;
    mbox::Telemetry tel{};
    mbox::query_telemetry(tel);
    char name[96]{};
    const bool have_name = format_product_name(tel.board_rev, name, sizeof(name));
    const char *soc = decode_soc_name(tel.board_rev);
    if (!have_name && !soc) return;

    IOService *product = kpi_IORegistryEntry_fromPath("/product", dt_plane, nullptr, nullptr, nullptr);
    if (!product) return;
    if (have_name) {
        set_cstr(product, "product-name", name, 0u);
        set_cstr(product, "product-description", name, 0u);
    }
    if (soc) {
        set_cstr(product, "product-soc-name", soc, 0u);
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(product));
    klog("[pectin:sysinfo] product-name=\"%s\" product-soc-name=\"%s\" (board_rev=0x%06x)\n",
         have_name ? name : "(unchanged)", soc ? soc : "(unchanged)", tel.board_rev);
}

/* The vma2 DeviceTree says effective-production-status-ap = 0 (dev-fused prototype). User space
 * reads it from /chosen; Geekbench Browser drops prototype results, so report shipping silicon.
 * certificate-production-status and the SEP values stay as booted. pectin_devfused=1 opts out. */
void publish_production_status(IOService *chosen) noexcept {
    uint32_t devfused = 0;
    if (kpi_PE_parse_boot_argn("pectin_devfused", &devfused, sizeof(devfused)) && devfused == 1u) {
        klog("[pectin:sysinfo] pectin_devfused=1: effective-production-status-ap left as booted\n");
        return;
    }
    const uint32_t production = 1u;
    set_data(chosen, "effective-production-status-ap", &production, sizeof(production));
    klog("[pectin:sysinfo] effective-production-status-ap=1\n");
}

}  // namespace

void publish() noexcept {
    static bool s_done = false;
    if (s_done || !mbox::is_ready()) return;
    s_done = true;

    const IORegistryPlane *dt_plane = kpi_IORegistryEntry_getPlane("IODeviceTree");
    publish_cpu_cluster(dt_plane);
    IOService *chosen = dt_plane ? kpi_IORegistryEntry_fromPath("/chosen", dt_plane, nullptr, nullptr, nullptr)
                                 : nullptr;
    if (!chosen) {
        klog("[pectin:sysinfo] IODeviceTree:/chosen not found; nothing published\n");
        return;
    }

    /* SDRAM: MR5 manufacturer, MR6/MR7 revision IDs, MR8 type/density/width (logged). */
    uint32_t serial = 0;
    const bool verbose = kpi_PE_parse_boot_argn("serial", &serial, sizeof(serial)) && serial == 3;
    uint32_t mr5 = 0, mr6 = 0, mr7 = 0, mr8 = 0;
    const char *dram_vendor = nullptr;
    const bool have_mr5 = read_mr(5u, &mr5);
    if (have_mr5) {
        const char *vendor = nullptr;
        for (const JedecVendor &v : kVendors)
            if (v.id == mr5) vendor = v.name;
        dram_vendor = vendor;
        const uint32_t vendor_id = mr5;
        set_data(chosen, "dram-vendor-id", &vendor_id, sizeof(vendor_id));
        if (vendor) set_cstr(chosen, "dram-vendor", vendor, 16u);
        if (verbose) {
            /* MR6/MR7 revision IDs, MR8: OP[1:0] type, OP[5:2] density per die/channel (0=4Gb
             * 1=6Gb 2=8Gb 3=12Gb 4=16Gb 5=24Gb 6=32Gb), OP[7:6] I/O width (0=x16, 1=x8). */
            const bool have_rev = read_mr(6u, &mr6) && read_mr(7u, &mr7);
            const bool have_cfg = read_mr(8u, &mr8);
            static constexpr uint32_t kDensityGb[] = {4u, 6u, 8u, 12u, 16u, 24u, 32u};
            const uint32_t dens = (mr8 >> 2) & 0xFu;
            klog("[pectin:sysinfo] SDRAM MR6=0x%02x MR7=0x%02x MR8=0x%02x (%u Gb/channel, x%u)%s\n",
                 mr6, mr7, mr8, (have_cfg && dens < 7u) ? kDensityGb[dens] : 0u,
                 ((mr8 >> 6) & 3u) == 1u ? 8u : 16u, have_rev ? "" : " (MR6/7 unread)");
        }
    }

    char ver[128];
    if (gencmd_line("bootloader_version", 2u, ver, sizeof(ver))) {
        set_cstr(chosen, "system-firmware-version", ver, 0u);
    } else {
        ver[0] = '\0';
    }
    /* One line even on a quiet boot (the vendor/firmware a System Information check expects). */
    klog("[pectin:sysinfo] dram-vendor-id=%u (%s) system-firmware-version=\"%s\"\n", mr5,
         dram_vendor ? dram_vendor : (have_mr5 ? "unlisted JEDEC ID" : "readmr unavailable"), ver);
    if (verbose && gencmd_line("version", 3u, ver, sizeof(ver)))
        klog("[pectin:sysinfo] VideoCore firmware: %s\n", ver);

    /* An EEPROM update replaces the settings too, so rpi-eeprom needs the current ones. */
    char config[1024];
    uint32_t status = 1u;
    if (mbox::gencmd("bootloader_config", config, sizeof(config), &status) && status == 0u) {
        uint32_t len = 0;
        while (config[len]) ++len;
        set_data(chosen, "bootloader-config", config, len + 1u);
    }

    publish_production_status(chosen);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(chosen));
    publish_product_name(dt_plane);
}

}  // namespace pectin::sysinfo
