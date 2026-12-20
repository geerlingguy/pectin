/*
 * pectin-amdgpu: bring up a display on an AMD Polaris (DCE 11.2) GPU on the
 * Pi 5's external PCIe port, from user space.
 *
 * The kext posts the card at boot (drivers/pci/pcie1_devices.cpp) and lets
 * an administrator map its BARs through PectinPCIe1UserClient. This tool maps
 * the register and VRAM BARs, runs the VBIOS display command tables through
 * the same AtomBIOS interpreter (drivers/pci/atom_bios.cpp), programs the
 * graphics surface and draws a test pattern.
 *
 * The mode-set sequence and the command table arguments follow Linux amdgpu's
 * non-DC display path at v6.12/v6.18: dce_v11_0.c, atombios_crtc.c,
 * atombios_encoders.c, atombios_i2c.c and amdgpu_atombios.c (MIT, Copyright
 * Advanced Micro Devices, Inc.). Register offsets and fields come from
 * dce_11_2_d.h and dce_11_2_sh_mask.h; table layouts from atombios.h. Only
 * single-link TMDS (DVI, or HDMI without audio) on one CRTC is handled.
 *
 * Usage: sudo pectin-amdgpu info | modeset [options] | pattern | off
 *        pectin-amdgpu info --rom FILE    (no hardware: parse a VBIOS dump)
 */

#include "atom_bios.hpp"
#include "desktop_mac.hpp"
#include "gfx8.hpp"
#include "pm/pectin_pm.h"

#include <cerrno>
#include <csignal>
#include <cstdarg>
#include <ctime>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cstring>
#include <ctime>
#include <unistd.h>
#include <string>
#include <vector>

#ifdef __APPLE__
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <mach/mach.h>
#include <libkern/OSCacheControl.h>
#include <fcntl.h>
#include <sys/mman.h>
#include "../../../graphics/compositor/scanout_damage.h"
#include "../../../graphics/compositor/rx_scanout.h"
#include <mach/mach_time.h>
#include <sys/stat.h>
#include <csignal>
#include <cerrno>
#endif

bool g_atom_trace = false;

namespace {

namespace atom = pectin::pci::atom;

// ---------------------------------------------------------------------------
// AtomBIOS master table indices and constants (atombios.h, ObjectID.h)
// ---------------------------------------------------------------------------
enum Command : int {
    kDIGxEncoderControl = 4,
    kSetPixelClock = 12,
    kEnableDispPowerGating = 13,
    kEnableScaler = 33,
    kBlankCRTC = 34,
    kEnableCRTC = 35,
    kSetCRTC_OverScan = 40,
    kSelectCRTC_Source = 42,
    kUpdateCRTC_DoubleBufferRegisters = 44,
    kSetDCEClock = 46,
    kSetCRTC_UsingDTDTiming = 49,
    kProcessI2cChannelTransaction = 54,
    kDIG1TransmitterControl = 76,
};
enum Data : int { kFirmwareInfo = 4, kGPIO_Pin_LUT = 12, kObject_Header = 22 };

constexpr uint8_t ATOM_DISABLE = 0, ATOM_ENABLE = 1, ATOM_INIT = 7;
[[maybe_unused]] constexpr uint8_t ATOM_ENCODER_MODE_DP = 0;
constexpr uint8_t ATOM_ENCODER_MODE_DVI = 2, ATOM_ENCODER_MODE_HDMI = 3;
constexpr uint8_t ATOM_ENCODER_CMD_SETUP = 0x0f, ATOM_ENCODER_CMD_SETUP_PANEL_MODE = 0x10;
constexpr uint8_t ATOM_TRANSMITTER_ACTION_DISABLE = 0, ATOM_TRANSMITTER_ACTION_ENABLE = 1,
                  ATOM_TRANSMITTER_ACTION_INIT = 7;
constexpr uint8_t PANEL_8BIT_PER_COLOR = 2;
constexpr uint8_t DCE_CLOCK_TYPE_DISPCLK = 0, DCE_CLOCK_TYPE_DPREFCLK = 1, ATOM_GCK_DFS = 8;
constexpr uint8_t ATOM_COMBOPHY_PLL0 = 20;
constexpr uint16_t ATOM_HSYNC_POLARITY = 2, ATOM_VSYNC_POLARITY = 4;
constexpr uint8_t HW_I2C_WRITE = 1, HW_I2C_READ = 0, HW_ASSISTED_I2C_STATUS_SUCCESS = 1;
constexpr uint8_t kAsicIntDig[7] = {0x03, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e}; // ASIC_INT_DIGn_ENCODER_ID

constexpr uint8_t ENCODER_OBJECT_ID_INTERNAL_UNIPHY = 0x1E, ENCODER_OBJECT_ID_INTERNAL_UNIPHY1 = 0x20,
                  ENCODER_OBJECT_ID_INTERNAL_UNIPHY2 = 0x21, ENCODER_OBJECT_ID_INTERNAL_UNIPHY3 = 0x25;
constexpr uint8_t GRAPH_OBJECT_TYPE_ENCODER = 2;
constexpr uint8_t ATOM_I2C_RECORD_TYPE = 1, ATOM_HPD_INT_RECORD_TYPE = 2, ATOM_MAX_OBJECT_RECORD_NUMBER = 22;
constexpr uint16_t ATOM_DEVICE_TV_CV_SUPPORT = 0x0004 | 0x0100; // TV1 | CV

const char *connector_name(uint8_t id) {
    switch (id) {
    case 0x01: return "DVI-I (single link)";
    case 0x02: return "DVI-I (dual link)";
    case 0x03: return "DVI-D (single link)";
    case 0x04: return "DVI-D (dual link)";
    case 0x05: return "VGA";
    case 0x0C: return "HDMI type A";
    case 0x0D: return "HDMI type B";
    case 0x13: return "DisplayPort";
    case 0x14: return "eDP";
    default: return "other";
    }
}
bool is_dp(uint8_t connector_id) { return connector_id == 0x13 || connector_id == 0x14; }
bool is_hdmi(uint8_t connector_id) { return connector_id == 0x0C || connector_id == 0x0D; }

// ---------------------------------------------------------------------------
// DCE 11.2 registers (dword offsets, dce_11_2_d.h) for CRTC 0. Add
// kCrtcOffset[n] for other CRTCs (vid.h CRTCn_REGISTER_OFFSET).
// ---------------------------------------------------------------------------
constexpr uint32_t kCrtcOffset[6] = {0x0, 0x200, 0x400, 0x2600, 0x2800, 0x2a00};
constexpr uint32_t kHpdOffset[6] = {0x0, 0x8, 0x10, 0x18, 0x20, 0x28};
enum : uint32_t {
    mmVGA_RENDER_CONTROL = 0xc0,
    mmVGA_HDP_CONTROL = 0xca,
    mmD1VGA_CONTROL = 0xcc,
    mmPIPE0_DMIF_BUFFER_CONTROL = 0x321,
    mmMC_VM_FB_LOCATION = 0x809,
    mmCONFIG_MEMSIZE = 0x150a,
    mmHDP_MEM_COHERENCY_FLUSH_CNTL = 0x1520,
    mmDC_HPD_INT_STATUS = 0x1898,
    mmDC_HPD_CONTROL = 0x189a,
    mmGRPH_ENABLE = 0x1a00,
    mmGRPH_CONTROL = 0x1a01,
    mmGRPH_LUT_10BIT_BYPASS = 0x1a02,
    mmGRPH_SWAP_CNTL = 0x1a03,
    mmGRPH_PRIMARY_SURFACE_ADDRESS = 0x1a04,
    mmGRPH_SECONDARY_SURFACE_ADDRESS = 0x1a05,
    mmGRPH_PITCH = 0x1a06,
    mmGRPH_PRIMARY_SURFACE_ADDRESS_HIGH = 0x1a07,
    // CRTC 0 hardware cursor (dce_11_2_d.h); its image rows are 128 pixels apart.
    mmCUR_CONTROL = 0x1a66,
    mmCUR_SURFACE_ADDRESS = 0x1a67,
    mmCUR_SIZE = 0x1a68,
    mmCUR_SURFACE_ADDRESS_HIGH = 0x1a69,
    mmCUR_POSITION = 0x1a6a,
    mmCUR_HOT_SPOT = 0x1a6b,
    mmCUR_UPDATE = 0x1a6e,
    mmGRPH_SECONDARY_SURFACE_ADDRESS_HIGH = 0x1a08,
    mmGRPH_SURFACE_OFFSET_X = 0x1a09,
    mmGRPH_SURFACE_OFFSET_Y = 0x1a0a,
    mmGRPH_X_START = 0x1a0b,
    mmGRPH_Y_START = 0x1a0c,
    mmGRPH_X_END = 0x1a0d,
    mmGRPH_Y_END = 0x1a0e,
    mmINPUT_GAMMA_CONTROL = 0x1a10,
    mmGRPH_UPDATE = 0x1a11,
    mmGRPH_FLIP_CONTROL = 0x1a12,
    mmPRESCALE_GRPH_CONTROL = 0x1a2d,
    mmINPUT_CSC_CONTROL = 0x1a35,
    mmOUTPUT_CSC_CONTROL = 0x1a3c,
    mmDENORM_CONTROL = 0x1a50,
    mmDEGAMMA_CONTROL = 0x1a58,
    mmGAMUT_REMAP_CONTROL = 0x1a59,
    mmDC_LUT_RW_MODE = 0x1a78,
    mmDC_LUT_RW_INDEX = 0x1a79,
    mmDC_LUT_30_COLOR = 0x1a7c,
    mmDC_LUT_WRITE_EN_MASK = 0x1a7e,
    mmDC_LUT_CONTROL = 0x1a80,
    mmDC_LUT_BLACK_OFFSET_BLUE = 0x1a81,
    mmDC_LUT_BLACK_OFFSET_GREEN = 0x1a82,
    mmDC_LUT_BLACK_OFFSET_RED = 0x1a83,
    mmDC_LUT_WHITE_OFFSET_BLUE = 0x1a84,
    mmDC_LUT_WHITE_OFFSET_GREEN = 0x1a85,
    mmDC_LUT_WHITE_OFFSET_RED = 0x1a86,
    mmREGAMMA_CONTROL = 0x1aa0,
    mmALPHA_CONTROL = 0x1abc,
    mmLB_DATA_FORMAT = 0x1ac0,
    mmLB_MEMORY_CTRL = 0x1ac1,
    mmLB_DESKTOP_HEIGHT = 0x1ac3,
    mmVIEWPORT_START = 0x1b5c,
    mmVIEWPORT_SIZE = 0x1b5d,
    mmCRTC_H_TOTAL = 0x1b80,
    mmCRTC_V_TOTAL = 0x1b87,
    mmCRTC_CONTROL = 0x1b9c,
    mmCRTC_BLANK_CONTROL = 0x1b9d,
    mmCRTC_STATUS = 0x1ba3,
    mmCRTC_STATUS_POSITION = 0x1ba4,
    mmCRTC_STATUS_FRAME_COUNT = 0x1ba6,
    mmCRTC_MASTER_UPDATE_MODE = 0x1bbe,
    mmDC_GPIO_HPD_A = 0x488d,
};

// ---------------------------------------------------------------------------
// Device access
// ---------------------------------------------------------------------------
struct Device {
    volatile uint32_t *regs = nullptr;
    uint64_t regsSize = 0;
    volatile uint8_t *vram = nullptr;
    uint64_t vramSize = 0;
    std::vector<uint8_t> rom;
    uint16_t deviceId = 0, subsystemVendor = 0, subsystemId = 0;
    uint8_t revision = 0;
    bool offline = false; // --rom: no hardware, registers read as zero

    uint32_t rd(uint32_t reg) const {
        if (offline) return 0;
        const uint64_t off = uint64_t(reg) * 4;
        if (off + 4 <= regsSize) return regs[reg];
        regs[0] = uint32_t(off); // mmMM_INDEX
        return regs[1];          // mmMM_DATA
    }
    void wr(uint32_t reg, uint32_t value) const {
        if (offline) return;
        const uint64_t off = uint64_t(reg) * 4;
        if (off + 4 <= regsSize) {
            regs[reg] = value;
            return;
        }
        regs[0] = uint32_t(off);
        regs[1] = value;
    }
    void mask(uint32_t reg, uint32_t clear, uint32_t set) const { wr(reg, (rd(reg) & ~clear) | set); }
};

uint32_t card_rd(void *cookie, uint32_t reg) { return static_cast<Device *>(cookie)->rd(reg); }
void card_wr(void *cookie, uint32_t reg, uint32_t value) { static_cast<Device *>(cookie)->wr(reg, value); }

[[noreturn]] void die(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
    exit(1);
}

#ifdef __APPLE__
uint64_t cf_number(CFDictionaryRef dict, const char *key) {
    CFStringRef k = CFStringCreateWithCString(nullptr, key, kCFStringEncodingUTF8);
    auto n = static_cast<CFNumberRef>(CFDictionaryGetValue(dict, k));
    CFRelease(k);
    uint64_t v = 0;
    if (n) CFNumberGetValue(n, kCFNumberSInt64Type, &v);
    return v;
}

void open_hardware(Device &dev) {
    io_iterator_t it = 0;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("PectinPCIe1Device"), &it) !=
        KERN_SUCCESS)
        die("no PectinPCIe1Device services (is the GPU attached and the kernel current?)");
    io_service_t gpu = 0;
    while (io_service_t s = IOIteratorNext(it)) {
        CFTypeRef rom = IORegistryEntryCreateCFProperty(s, CFSTR("PectinVBIOS"), kCFAllocatorDefault, 0);
        if (rom && CFGetTypeID(rom) == CFDataGetTypeID()) {
            const auto *bytes = CFDataGetBytePtr(static_cast<CFDataRef>(rom));
            dev.rom.assign(bytes, bytes + CFDataGetLength(static_cast<CFDataRef>(rom)));
            gpu = s;
        } else {
            IOObjectRelease(s);
        }
        if (rom) CFRelease(rom);
        if (gpu) break;
    }
    IOObjectRelease(it);
    if (!gpu) die("no PCIe1 display controller with a PectinVBIOS property");
    auto pci_id = [&](CFStringRef key) -> uint32_t {
        uint32_t v = 0;
        CFTypeRef d = IORegistryEntryCreateCFProperty(gpu, key, kCFAllocatorDefault, 0);
        if (d && CFGetTypeID(d) == CFDataGetTypeID())
            CFDataGetBytes(static_cast<CFDataRef>(d),
                           CFRangeMake(0, std::min<CFIndex>(4, CFDataGetLength(static_cast<CFDataRef>(d)))),
                           reinterpret_cast<UInt8 *>(&v));
        if (d) CFRelease(d);
        return v;
    };
    dev.deviceId = uint16_t(pci_id(CFSTR("device-id")));
    dev.revision = uint8_t(pci_id(CFSTR("revision-id")));
    dev.subsystemVendor = uint16_t(pci_id(CFSTR("subsystem-vendor-id")));
    dev.subsystemId = uint16_t(pci_id(CFSTR("subsystem-id")));

    int regsBar = -1, vramBar = -1;
    uint64_t vramSize = 0;
    CFTypeRef bars = IORegistryEntryCreateCFProperty(gpu, CFSTR("PectinBARs"), kCFAllocatorDefault, 0);
    if (bars && CFGetTypeID(bars) == CFArrayGetTypeID()) {
        for (CFIndex i = 0; i < CFArrayGetCount(static_cast<CFArrayRef>(bars)); ++i) {
            auto d = static_cast<CFDictionaryRef>(CFArrayGetValueAtIndex(static_cast<CFArrayRef>(bars), i));
            const uint64_t index = cf_number(d, "index"), size = cf_number(d, "size"), flags = cf_number(d, "flags");
            if (!(flags & 2) && size >= (256u << 10)) regsBar = int(index);
            if ((flags & 2) && size > vramSize) {
                vramBar = int(index);
                vramSize = size;
            }
        }
    }
    if (bars) CFRelease(bars);
    if (regsBar < 0 || vramBar < 0) die("could not identify the register and VRAM BARs");

    io_connect_t conn = 0;
    const kern_return_t kr = IOServiceOpen(gpu, mach_task_self(), 0, &conn);
    IOObjectRelease(gpu);
    if (kr != KERN_SUCCESS) die("IOServiceOpen failed (0x%x); run with sudo and a kernel with PectinPCIe1UserClient", kr);
    mach_vm_address_t addr = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(conn, uint32_t(regsBar), mach_task_self(), &addr, &size, kIOMapAnywhere) != KERN_SUCCESS)
        die("could not map register BAR%d", regsBar);
    dev.regs = reinterpret_cast<volatile uint32_t *>(addr);
    dev.regsSize = size;
    addr = 0;
    size = 0;
    if (IOConnectMapMemory64(conn, uint32_t(vramBar), mach_task_self(), &addr, &size, kIOMapAnywhere) != KERN_SUCCESS)
        die("could not map VRAM BAR%d", vramBar);
    dev.vram = reinterpret_cast<volatile uint8_t *>(addr);
    dev.vramSize = size;
    printf("Mapped BAR%d registers (%llu KiB) and BAR%d VRAM aperture (%llu MiB)\n", regsBar,
           (unsigned long long)dev.regsSize >> 10, vramBar, (unsigned long long)dev.vramSize >> 20);
}

// PectinPolarisAccelerator (drivers/pci/polaris_accel.hpp): any user can open it.
io_connect_t open_accelerator() {
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("PectinPolarisAccelerator"));
    if (!svc) die("no PectinPolarisAccelerator (needs a kernel with it, booted with the card posted)");
    io_connect_t conn = 0;
    const kern_return_t kr = IOServiceOpen(svc, mach_task_self(), 0, &conn);
    IOObjectRelease(svc);
    if (kr != KERN_SUCCESS) die("could not open PectinPolarisAccelerator (0x%x)", kr);
    return conn;
}
io_connect_t g_accel = 0;
uint32_t accel_submit(void *, uint64_t ib, uint32_t dwords) {
    const uint64_t in[2] = {ib, dwords};
    uint64_t fence = 0;
    uint32_t n = 1;
    const kern_return_t kr = IOConnectCallScalarMethod(g_accel, 1, in, 2, &fence, &n);
    if (kr != KERN_SUCCESS) fprintf(stderr, "SUBMIT returned 0x%x\n", kr);
    return kr == KERN_SUCCESS ? uint32_t(fence) : 0;
}
bool accel_wait(void *, uint32_t fence) {
    const uint64_t in[2] = {fence, 2000000};
    uint64_t last = 0;
    uint32_t n = 1;
    const kern_return_t kr = IOConnectCallScalarMethod(g_accel, 2, in, 2, &last, &n);
    if (kr != KERN_SUCCESS) fprintf(stderr, "WAIT for fence %u returned 0x%x (last fence %llu)\n", fence, kr,
                                    (unsigned long long)last);
    return kr == KERN_SUCCESS;
}

// Root: gives the GFX ring that gfx_init started to the kernel.
void hand_off(const pectin::amdgpu::Handoff &h) {
    const io_connect_t conn = open_accelerator();
    const uint64_t in[8] = {h.ringOffset, h.ringDwords, h.wptr, h.fenceOffset, h.fence, h.fbMc, h.clientOffset,
                            h.clientBytes};
    const kern_return_t kr = IOConnectCallScalarMethod(conn, 3, in, 8, nullptr, nullptr);
    IOServiceClose(conn);
    if (kr != KERN_SUCCESS) die("HANDOFF failed (0x%x)", kr);
}

// No root needed: maps the VRAM aperture through the accelerator and runs a
// PACO kernel's checks through the kernel's ring.
int client_run_kernel(const char *path, const char *check) {
    g_accel = open_accelerator();
    uint64_t info[7] = {};
    uint32_t n = 7;
    if (IOConnectCallScalarMethod(g_accel, 0, nullptr, 0, info, &n) != KERN_SUCCESS) die("INFO failed");
    if (!info[0]) die("the GPU is not running yet: run 'sudo pectin-amdgpu gfx-init' first");
    mach_vm_address_t addr = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(g_accel, 0, mach_task_self(), &addr, &size, kIOMapAnywhere) != KERN_SUCCESS)
        die("could not map the VRAM aperture");
    printf("Running as uid %u through PectinPolarisAccelerator: %llu MiB VRAM, aperture %llu MiB mapped, "
           "last fence %llu\n", unsigned(getuid()), (unsigned long long)info[2], (unsigned long long)size >> 20,
           (unsigned long long)info[6]);
    if (info[4] + info[5] > size) die("the client area lies outside the aperture");
    pectin::amdgpu::Bus bus{};
    bus.vram = reinterpret_cast<volatile uint8_t *>(addr);
    bus.vramSize = size;
    bus.submit = accel_submit;
    bus.wait = accel_wait;
    bus.fbMc = info[3];
    bus.area = info[4];
    return pectin::amdgpu::gfx_client_run_kernel(bus, path, check);
}

// host-test: the GPU and host memory (HOSTALLOC) one small step at a time, a
// line printed and flushed before each, so when a step hangs the machine the
// last line over ssh shows which. No root needed (after gfx-init).
namespace hosttest {
constexpr uint32_t kCopyData = 0x40, kWriteData = 0x37, kNop = 0x10;
constexpr uint32_t pk3(uint32_t op, uint32_t n) { return 3u << 30 | (n & 0x3fff) << 16 | op << 8; }
volatile uint32_t *g_vram;
uint64_t g_fbMc, g_blk;
uint32_t g_n;
void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void say(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    printf("\n");
    fflush(stdout);
}
void emit(uint32_t v) { g_vram[(g_blk >> 2) + g_n++] = v; }
// COPY_DATA one dword memory -> memory (SRC_SEL 1 memory, DST_SEL 5 memory, WR_CONFIRM)
void copy_dword(uint64_t src, uint64_t dst) {
    emit(pk3(kCopyData, 4));
    emit(1u << 0 | 5u << 8 | 1u << 20);
    emit(uint32_t(src));
    emit(uint32_t(src >> 32));
    emit(uint32_t(dst));
    emit(uint32_t(dst >> 32));
}
void write_dword(uint64_t dst, uint32_t v) {
    emit(pk3(kWriteData, 3));
    emit(5u << 8 | 1u << 20);
    emit(uint32_t(dst));
    emit(uint32_t(dst >> 32));
    emit(v);
}
bool run(const char *what) {
    while (g_n & 7) emit(pk3(kNop, 0x3fff));
    __asm__ volatile("dsb sy" ::: "memory");
    say("  submitting: %s", what);
    const uint32_t fence = accel_submit(nullptr, g_fbMc + g_blk, g_n);
    g_n = 0;
    const bool ok = fence && accel_wait(nullptr, fence);
    say("  %s: %s", what, ok ? "fence signalled" : "FAILED (no fence)");
    return ok;
}
} // namespace hosttest

int host_test(int steps) {
    using namespace hosttest;
    g_accel = open_accelerator();
    uint64_t info[7] = {};
    uint32_t n = 7;
    if (IOConnectCallScalarMethod(g_accel, 0, nullptr, 0, info, &n) != KERN_SUCCESS || !info[0])
        die("the GPU is not running: run 'sudo pectin-amdgpu gfx-init' first");
    mach_vm_address_t addr = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(g_accel, 0, mach_task_self(), &addr, &size, kIOMapAnywhere) != KERN_SUCCESS)
        die("could not map the VRAM aperture");
    g_vram = reinterpret_cast<volatile uint32_t *>(addr);
    g_fbMc = info[3];
    uint64_t in[2] = {64u << 10, 0}, out[2] = {};
    n = 1;
    if (IOConnectCallScalarMethod(g_accel, 4, in, 2, out, &n) != KERN_SUCCESS) die("ALLOC failed");
    g_blk = out[0];
    const uint64_t data = g_blk + 0x8000; // VRAM words the GPU copies host words into
    volatile uint32_t *vw = g_vram + (data >> 2);
    for (int i = 0; i < 8; ++i) vw[i] = 0xdeadbeef;
    __asm__ volatile("dsb sy" ::: "memory");
    say("step 0: VRAM block at aperture 0x%llx, fbMc 0x%llx", (unsigned long long)g_blk, (unsigned long long)g_fbMc);
    vw[4] = 0x5a5a1234;
    __asm__ volatile("dsb sy" ::: "memory");
    copy_dword(g_fbMc + data + 16, g_fbMc + data + 20);
    if (!run("VRAM -> VRAM COPY_DATA (sanity)")) return 1;
    say("  VRAM copy gave 0x%08x (want 0x5a5a1234)", vw[5]);
    if (vw[5] != 0x5a5a1234) return 1;

    in[0] = 64u << 10;
    n = 2;
    if (IOConnectCallScalarMethod(g_accel, 6, in, 1, out, &n) != KERN_SUCCESS) die("HOSTALLOC failed (old kernel?)");
    const uint64_t host = out[0], index = out[1];
    say("step 1: HOSTALLOC 64 KiB -> bus/GPU address 0x%llx, index %llu", (unsigned long long)host,
        (unsigned long long)index);
    if (steps < 2) return 0;

    say("step 2: GPU READS one host dword (COPY_DATA host -> VRAM); want 0 (zeroed by the kernel)");
    copy_dword(host, g_fbMc + data);
    if (!run("read host word 0")) return 1;
    say("  VRAM now 0x%08x (0xdeadbeef: the copy didn't land)", vw[0]);
    if (steps < 3) return 0;

    say("step 3: GPU WRITES one host dword (WRITE_DATA 0x600df00d), then reads it back into VRAM");
    write_dword(host, 0x600df00d);
    copy_dword(host, g_fbMc + data + 4);
    if (!run("write host word 0 + read back")) return 1;
    say("  read back 0x%08x (want 0x600df00d)", vw[1]);
    if (steps < 4) return 0;

    say("step 4: CPU maps the host memory (write-combined) and reads word 0");
    addr = 0;
    size = 0;
    if (IOConnectMapMemory64(g_accel, uint32_t(index + 1), mach_task_self(), &addr, &size, kIOMapAnywhere) !=
        KERN_SUCCESS)
        die("map failed");
    volatile uint32_t *hw = reinterpret_cast<volatile uint32_t *>(addr);
    say("  mapped %llu KiB; word 0 = 0x%08x (want 0x600df00d)", (unsigned long long)size >> 10, hw[0]);
    if (steps < 5) return 0;

    // values differ per run: a kept (reused) region still holds the last run's
    const uint32_t seed = uint32_t(time(nullptr)) << 8;
    say("step 5: CPU writes word 1 = 0x%08x (dsb only), GPU reads it into VRAM", seed | 1);
    hw[1] = seed | 1;
    __asm__ volatile("dsb sy" ::: "memory");
    copy_dword(host + 4, g_fbMc + data + 8);
    if (!run("read CPU-written host word")) return 1;
    say("  VRAM now 0x%08x (want 0x%08x)", vw[2], seed | 1);
    if (steps < 6) return 0;

    say("step 6: CPU writes +4096 = 0x%08x (dsb only) and +8192 = 0x%08x (dsb + sys_dcache_flush),", seed | 2,
        seed | 3);
    say("        GPU reads both in one submission");
    hw[1024] = seed | 2;
    hw[2048] = seed | 3;
    __asm__ volatile("dsb sy" ::: "memory");
    sys_dcache_flush((void *)(hw + 2048), 64);
    copy_dword(host + 4096, g_fbMc + data + 12);
    copy_dword(host + 8192, g_fbMc + data + 24);
    if (!run("read both")) return 1;
    say("  +4096 (no flush): 0x%08x (want 0x%08x); +8192 (flushed): 0x%08x (want 0x%08x)", vw[3], seed | 2, vw[6],
        seed | 3);
    say("  CPU view: +4096 0x%08x, +8192 0x%08x", hw[1024], hw[2048]);
    if (steps < 7) return 0;

    say("step 7: CPU writes +12288 = 0x%08x, then 'dc civac' on it from user space (SIGILL here = not allowed),",
        seed | 4);
    say("        GPU reads it");
    hw[3072] = seed | 4;
    __asm__ volatile("dc civac, %0\n\tdsb sy" ::"r"(hw + 3072) : "memory");
    say("  dc civac ran");
    copy_dword(host + 12288, g_fbMc + data + 28);
    if (!run("read civac'd word")) return 1;
    say("  +12288 (dc civac): 0x%08x (want 0x%08x)", vw[7], seed | 4);

    say("step 8: GPU writes +16384 = 0x%08x; CPU reads it twice (plain, then after dc civac)", seed | 5);
    (void)hw[4096]; // pull the line into the CPU cache first, if the mapping is cacheable
    write_dword(host + 16384, seed | 5);
    if (!run("GPU write")) return 1;
    const uint32_t plain = hw[4096];
    __asm__ volatile("dc civac, %0\n\tdsb sy" ::"r"(hw + 4096) : "memory");
    say("  plain read 0x%08x, after civac 0x%08x (want 0x%08x)", plain, hw[4096], seed | 5);
    say("RESULT: host memory steps done; exiting (a hang after this line is teardown)");
    return 0;
}
// desktop's GPU copy path: frames go into host memory (HOSTALLOC, contiguous
// Pi RAM the GPU reaches over PCIe), and the GPU's command processor copies the
// changed rows into the scanout surface with DMA_DATA. CPU stores to the VRAM
// BAR run at ~100 MB/s; GPU DMA from Pi RAM at ~490 MB/s on a Gen 3 link (gfx-init
// retrains it). Needs gfx-init (the kernel owns the ring); any user may do this.
namespace dmadesk {
constexpr uint32_t kDmaData = 0x50, kNop = 0x10, kIbBytes = 64u << 10, kPiece = 1u << 20;
constexpr uint32_t pk3(uint32_t op, uint32_t n) { return 3u << 30 | (n & 0x3fff) << 16 | op << 8; }
struct State {
    volatile uint32_t *aperture = nullptr;
    uint64_t fbMc = 0, ibOff = 0, hostMc = 0, hostBytes = 0, scanMc = 0;
    uint8_t *host = nullptr;
    uint32_t W = 0, H = 0, pitch = 0;
    uint32_t ib[kIbBytes / 4];
    uint32_t n = 0, packets = 0;
    uint64_t used = 0;
    double gpuMs = 0;
    uint64_t submits = 0;
} g;

void clean(const void *p, uint64_t bytes) {
    const uintptr_t end = uintptr_t(p) + bytes;
    for (uintptr_t a = uintptr_t(p) & ~63ull; a < end; a += 64) __asm__ volatile("dc civac, %0" ::"r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

// Submits the queued copies and waits for them (the host area is reused next).
bool flush() {
    if (!g.n) return true;
    g.ib[g.n - 6] |= 1u << 31;  // last packet's header word: CP_SYNC
    g.ib[g.n - 1] &= ~(1u << 21); // ...and write confirm
    while (g.n & 7) g.ib[g.n++] = pk3(kNop, 0x3fff);
    clean(g.host, g.used);
    volatile uint32_t *dst = g.aperture + (g.ibOff >> 2);
    for (uint32_t i = 0; i < g.n; ++i) dst[i] = g.ib[i];
    __asm__ volatile("dsb sy" ::: "memory");
    timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    const uint32_t fence = accel_submit(nullptr, g.fbMc + g.ibOff, g.n);
    const bool ok = fence && accel_wait(nullptr, fence);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    g.gpuMs += (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
    ++g.submits;
    g.n = g.packets = 0;
    g.used = 0;
    return ok;
}

// One DMA_DATA packet: host bytes [hostOff, +bytes) to scanout byte offset 'to'.
// ENGINE ME, DST_SEL/SRC_SEL 0 (memory), no write confirm until the batch's last.
void packet(uint64_t hostOff, uint64_t to, uint32_t bytes) {
    const uint64_t src = g.hostMc + hostOff, dst = g.scanMc + to;
    uint32_t *o = g.ib + g.n;
    o[0] = pk3(kDmaData, 5);
    o[1] = 0;
    o[2] = uint32_t(src);
    o[3] = uint32_t(src >> 32);
    o[4] = uint32_t(dst);
    o[5] = uint32_t(dst >> 32);
    o[6] = bytes | 1u << 21;
    g.n += 7;
    ++g.packets;
}

// Room for 'bytes' more in host memory and one more packet, or flush first.
bool room(uint64_t bytes) {
    if (g.used + bytes <= g.hostBytes && g.n + 7 + 8 <= kIbBytes / 4) return true;
    return flush();
}

// Rows of 'w' pixels with alpha forced opaque (the scanout surface is ARGB).
void put_rows(uint8_t *to, const uint8_t *base, size_t stride, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
              size_t toPitch) {
    for (uint32_t r = 0; r < h; ++r) {
        const uint32_t *s = reinterpret_cast<const uint32_t *>(base + size_t(y + r) * stride) + x;
        uint32_t *d = reinterpret_cast<uint32_t *>(to + size_t(r) * toPitch);
        for (uint32_t i = 0; i < w; ++i) d[i] = s[i] | 0xff000000u;
    }
}

int copy_rects(void *, const uint8_t *base, size_t stride, const uint32_t (*rects)[4], unsigned count) {
    const uint64_t rowBytes = uint64_t(g.pitch) * 4;
    for (unsigned k = 0; k < count; ++k) {
        const uint32_t x = rects[k][0], y = rects[k][1], w = rects[k][2], h = rects[k][3];
        if (!w || !h) continue;
        if (x == 0 && w == g.W) {
            // whole rows: one span in the scanout's layout, cut into pieces
            for (uint32_t r = 0; r < h;) {
                uint32_t rows = uint32_t(std::min<uint64_t>(kPiece / rowBytes, h - r));
                if (!rows) rows = 1;
                if (!room(rows * rowBytes)) return 0;
                rows = uint32_t(std::min<uint64_t>(rows, (g.hostBytes - g.used) / rowBytes));
                put_rows(g.host + g.used, base, stride, 0, y + r, w, rows, rowBytes);
                packet(g.used, uint64_t(y + r) * rowBytes, uint32_t(rows * rowBytes));
                g.used += (rows * rowBytes + 63) & ~63ull;
                r += rows;
            }
        } else {
            const uint64_t bytes = uint64_t(w) * 4;
            for (uint32_t r = 0; r < h; ++r) {
                if (!room(bytes)) return 0;
                put_rows(g.host + g.used, base, stride, x, y + r, w, 1, bytes);
                packet(g.used, uint64_t(y + r) * rowBytes + uint64_t(x) * 4, uint32_t(bytes));
                g.used += (bytes + 63) & ~63ull;
            }
        }
    }
    return flush() ? 1 : 0;
}

void stats(void *, double *gpuMs, uint64_t *submits) {
    *gpuMs = g.gpuMs;
    *submits = g.submits;
}

// Sets up the GPU path for the scanout surface at MC address scanMc; false: use CPU copies.
bool open(uint64_t scanMc, uint32_t W, uint32_t H, uint32_t pitch) {
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("PectinPolarisAccelerator"));
    if (!svc) return false;
    const kern_return_t okOpen = IOServiceOpen(svc, mach_task_self(), 0, &g_accel);
    IOObjectRelease(svc);
    if (okOpen != KERN_SUCCESS) return false;
    uint64_t info[7] = {};
    uint32_t n = 7;
    if (IOConnectCallScalarMethod(g_accel, 0, nullptr, 0, info, &n) != KERN_SUCCESS || !info[0]) {
        fprintf(stderr, "the GPU's ring is not running (no gfx-init): copying frames with the CPU\n");
        return false;
    }
    mach_vm_address_t addr = 0;
    mach_vm_size_t size = 0;
    if (IOConnectMapMemory64(g_accel, 0, mach_task_self(), &addr, &size, kIOMapAnywhere) != KERN_SUCCESS) return false;
    g.aperture = reinterpret_cast<volatile uint32_t *>(addr);
    g.fbMc = info[3];
    uint64_t in[2] = {kIbBytes, 0}, out[2] = {};
    n = 1;
    if (IOConnectCallScalarMethod(g_accel, 4, in, 2, out, &n) != KERN_SUCCESS) return false;
    g.ibOff = out[0];
    kern_return_t hk = KERN_FAILURE;
    for (in[0] = 16u << 20; in[0] >= (2u << 20); in[0] >>= 1) {
        n = 2;
        hk = IOConnectCallScalarMethod(g_accel, 6, in, 1, out, &n);
        if (hk == KERN_SUCCESS) break;
    }
    if (hk != KERN_SUCCESS) {
        fprintf(stderr, "no host memory for the GPU (HOSTALLOC 0x%x): copying frames with the CPU\n", hk);
        return false;
    }
    g.hostMc = out[0];
    g.hostBytes = in[0];
    addr = 0;
    size = 0;
    if (IOConnectMapMemory64(g_accel, uint32_t(out[1] + 1) | 0x100u, mach_task_self(), &addr, &size, kIOMapAnywhere) !=
            KERN_SUCCESS ||
        size < g.hostBytes)
        return false;
    g.host = reinterpret_cast<uint8_t *>(addr);
    g.scanMc = scanMc;
    g.W = W;
    g.H = H;
    g.pitch = pitch;
    printf("Copying frames with GPU DMA through %llu MiB of host memory\n", (unsigned long long)(g.hostBytes >> 20));
    return true;
}

// Damage published by WindowServer's Metal plug-in (graphics/compositor/scanout_damage.h): which
// 128x64 cells changed since the frame the mirror copied last. false means "copy everything".
struct DamageReader {
    const RvDamageFile *f = nullptr;
    uint64_t gen = 0, used = 0;
    double retryAt = 0;
    unsigned silentFlips = 0; // flips that came with no new record: the writer is not publishing

    // true once the file is mapped and holds this layout (WindowServer publishes damage)
    bool live(double now) {
        if (!f) {
            if (now < retryAt) return false;
            retryAt = now + 1;
            const int fd = ::open(RV_DMG_PATH, O_RDONLY);
            if (fd < 0) return false;
            void *m = mmap(nullptr, RV_DMG_FILE_BYTES, PROT_READ, MAP_SHARED, fd, 0);
            ::close(fd);
            if (m == MAP_FAILED) return false;
            f = static_cast<const RvDamageFile *>(m);
            used = 0;
            gen = 0;
        }
        return f->magic == RV_DMG_MAGIC && f->version == RV_DMG_VERSION;
    }

    bool mask(double now, uint32_t W, uint32_t H, uint32_t rows[RV_DMG_ROWS]) {
        if (!live(now)) return false;
        const uint64_t g0 = __atomic_load_n(&f->generation, __ATOMIC_ACQUIRE);
        const uint64_t head = __atomic_load_n(&f->head, __ATOMIC_ACQUIRE);
        const uint64_t prev = used;
        const bool sameWriter = g0 == gen && head >= used && used;
        gen = g0;
        used = head;
        if (!sameWriter) return false;
        if (head == prev) {
            if (++silentFlips >= 3) return false;
        } else {
            silentFlips = 0;
        }
        // Records are written before their flip: take the last two used ones again.
        const uint64_t lower = prev >= 2 ? prev - 2 : 0;
        if (head - lower >= RV_DMG_RING) return false;
        for (unsigned i = 0; i < RV_DMG_ROWS; ++i) rows[i] = 0;
        for (uint64_t q = lower + 1; q <= head; ++q) {
            const RvDamageRecord *r = &f->ring[q % RV_DMG_RING];
            if (__atomic_load_n(&r->seq, __ATOMIC_ACQUIRE) != q) return false;
            const bool full = r->full || r->width != W || r->height != H;
            uint32_t got[RV_DMG_ROWS];
            memcpy(got, r->row, sizeof got);
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__atomic_load_n(&r->seq, __ATOMIC_ACQUIRE) != q || full) return false;
            for (unsigned i = 0; i < RV_DMG_ROWS; ++i) rows[i] |= got[i];
        }
        return true;
    }
};

// Queues copies of the Pi scanout rows [y0, y1) x [x0, x1) (pixels) into the card's scanout.
bool queue_region(uint64_t src, uint32_t spitch, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1,
                  uint64_t *bytesOut) {
    const uint64_t rowBytes = uint64_t(g.pitch) * 4;
    if (x0 == 0 && x1 == g.W && spitch == rowBytes) {
        for (uint64_t off = uint64_t(y0) * rowBytes, end = uint64_t(y1) * rowBytes; off < end; off += kPiece) {
            if (g.n + 7 + 8 > kIbBytes / 4 && !flush()) return false;
            const uint64_t bytes = std::min<uint64_t>(kPiece, end - off);
            packet(src + off - g.hostMc, off, uint32_t(bytes));
        }
    } else {
        for (uint32_t r = y0; r < y1; ++r) {
            if (g.n + 7 + 8 > kIbBytes / 4 && !flush()) return false;
            packet(src + uint64_t(r) * spitch + uint64_t(x0) * 4 - g.hostMc, uint64_t(r) * rowBytes + uint64_t(x0) * 4,
                   (x1 - x0) * 4);
        }
    }
    *bytesOut += uint64_t(x1 - x0) * 4 * (y1 - y0);
    return true;
}

volatile sig_atomic_t g_quit = 0;
void on_quit(int) { g_quit = 1; }

// The card's scanout is double-buffered so a copy never shows half done: frames go into
// the hidden surface, which is then flipped in at vertical blank (dce_v11_0_page_flip:
// GRPH_FLIP_CONTROL H_RETRACE_EN 0, write the primary address, read it back to post).
// GRPH_UPDATE bit 2 (GRPH_SURFACE_UPDATE_PENDING) stays set until the flip is taken.
constexpr uint32_t kSurfacePending = 0x4;
void flip_to(const Device &dev, uint64_t mc) {
    dev.wr(mmGRPH_PRIMARY_SURFACE_ADDRESS_HIGH, uint32_t(mc >> 32));
    dev.wr(mmGRPH_PRIMARY_SURFACE_ADDRESS, uint32_t(mc));
    (void)dev.rd(mmGRPH_PRIMARY_SURFACE_ADDRESS);
}
// Waits up to 50 ms for a flip to be taken; false if it never was.
bool flip_taken(const Device &dev) {
    for (int i = 0; i < 200; ++i) {
        if (!(dev.rd(mmGRPH_UPDATE) & kSurfacePending)) return true;
        usleep(250);
    }
    return false;
}

// WindowServer's own scanout buffers in VRAM (graphics/compositor/rx_scanout.h, /private/tmp/pectin_ws_rx_scanout):
// while WindowServer publishes frames, the display shows them directly (a flip per frame, no copy) and the Pi's
// display is not mirrored. Each frame names the Pi display buffer its swap flips to; the display shows the newest
// frame for the buffer the Pi shows now, so it changes when the Pi's display does (a picture QuartzCore commits
// in parts is shown only once whole). The ack file tells WindowServer which frame the display has taken, which
// one it has a flip to, and that this mirror is alive.
struct RxsFollower {
    const volatile RvRxsFile *f = nullptr;
    volatile RvRxsAck *ack = nullptr;
    uint64_t gen = 0, used = 0, pending = 0; // generation followed, newest frame flipped to, flip not yet latched
    uint64_t shownMc = 0;
    bool on = false;
    double retryAt = 0;
    uint64_t lastHead = 0;
    double headAt = 0;                       // when the newest frame appeared
    uint64_t frames = 0, fenceWaits = 0, matched = 0, untagged = 0, late = 0, raced = 0;

    void open(double now) {
        if (!ack) {
            const int fd = ::open(RV_RXS_ACK_PATH, O_RDWR | O_CREAT, 0644);
            if (fd >= 0 && ftruncate(fd, RV_RXS_FILE_BYTES) == 0) {
                fchmod(fd, 0644);
                void *m = mmap(nullptr, RV_RXS_FILE_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
                if (m != MAP_FAILED) {
                    ack = static_cast<volatile RvRxsAck *>(m);
                    ack->generation = 0;
                    ack->taken = 0;
                    ack->pending = 0;
                    ack->version = RV_RXS_VERSION;
                    ack->magic = RV_RXS_ACK_MAGIC;
                }
            }
            if (fd >= 0) ::close(fd);
        }
        if (!f && now >= retryAt) {
            retryAt = now + 0.5;
            const int fd = ::open(RV_RXS_PATH, O_RDONLY);
            if (fd < 0) return;
            void *m = mmap(nullptr, RV_RXS_FILE_BYTES, PROT_READ, MAP_SHARED, fd, 0);
            ::close(fd);
            if (m != MAP_FAILED) f = static_cast<const volatile RvRxsFile *>(m);
        }
    }

    // WindowServer publishes frames for a display of this size, and its process is alive
    bool live(uint32_t W, uint32_t H, uint32_t pitchPx) const {
        if (!f || f->magic != RV_RXS_MAGIC || f->version != RV_RXS_VERSION || !f->active) return false;
        if (f->width != W || f->height != H || f->pitch != pitchPx * 4 || f->format != 0) return false;
        const int pid = f->pid;
        return pid > 0 && (kill(pid, 0) == 0 || errno == EPERM);
    }

    // Frame k's ring entry, if it still holds k: its buffer, fence and Pi buffer tag
    bool entry(uint64_t k, uint32_t &index, uint32_t &fence, uint32_t &pi) const {
        const volatile RvRxsFrame *r = &f->ring[k % RV_RXS_RING];
        index = r->index;
        fence = r->fence;
        pi = r->pi;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        return __atomic_load_n(&r->seq, __ATOMIC_ACQUIRE) == k && index < RV_RXS_BUFFERS;
    }

    // One poll: heartbeat, the frame for the Pi's current buffer flipped in, latched flips acknowledged. piAddr is
    // the Pi's scanout bus address (selector 8). true while the display shows WindowServer's buffers (the caller
    // copies nothing then).
    bool atSwap = false;                     // /private/tmp/pectin_rx_scanout_atswap: wait for the Pi's swap
    double flagAt = -1;

    bool step(const Device &dev, double now, uint32_t W, uint32_t H, uint32_t pitchPx, uint64_t piAddr) {
        if (now - flagAt >= 0.5) {
            flagAt = now;
            const bool want = access("/private/tmp/pectin_rx_scanout_atswap", F_OK) == 0;
            if (want != atSwap) printf("  WindowServer's frames shown %s\n", want ? "at the Pi's swaps" : "at once");
            atSwap = want;
        }
        open(now);
        if (ack) __atomic_store_n(&ack->beat, mach_absolute_time(), __ATOMIC_RELEASE);
        if (!ack || !live(W, H, pitchPx)) {
            if (on) printf("  WindowServer stopped showing its own frames: mirroring the Pi's display again\n");
            on = false;
            pending = 0;
            if (ack) __atomic_store_n(&ack->pending, 0ull, __ATOMIC_RELEASE);
            return false;
        }
        const uint64_t g0 = __atomic_load_n(&f->generation, __ATOMIC_ACQUIRE);
        if (g0 != gen) {
            gen = g0;
            used = pending = lastHead = 0;
            __atomic_store_n(&ack->taken, 0ull, __ATOMIC_RELEASE);
            __atomic_store_n(&ack->pending, 0ull, __ATOMIC_RELEASE);
            __atomic_store_n(&ack->generation, g0, __ATOMIC_RELEASE);
            printf("  WindowServer's scanout buffers: %u from 0x%llx\n", RV_RXS_BUFFERS, (unsigned long long)f->mc[0]);
        }
        if (pending) { // one flip at a time: a flip replaced before it latched could not be told apart
            if (dev.rd(mmGRPH_UPDATE) & kSurfacePending) return on;
            __atomic_store_n(&ack->taken, pending, __ATOMIC_SEQ_CST);
            __atomic_store_n(&ack->pending, 0ull, __ATOMIC_SEQ_CST);
            pending = 0;
        }
        const uint64_t head = __atomic_load_n(&f->head, __ATOMIC_ACQUIRE);
        if (head != lastHead) { lastHead = head; headAt = now; }
        if (head <= used) return on;
        // the newest frame for the buffer the Pi shows; an untagged newest frame at once; any newest frame
        // after 100 ms (the Pi's swaps stopped, or its buffers are not the direct ones)
        const uint32_t page = uint32_t((piAddr & ((uint64_t(1) << 36) - 1)) >> 12);
        uint64_t pick = 0;
        uint32_t index = 0, fence = 0, pi = 0;
        for (uint64_t k = head; k > used && head - k < RV_RXS_RING; --k) {
            if (!entry(k, index, fence, pi)) continue;
                if (!atSwap || (pi && pi == page) || (!pi && k == head)) { pick = k; break; }
        }
        bool timed = false;
        if (!pick && now - headAt > 0.1 && entry(head, index, fence, pi)) { pick = head; timed = true; }
        if (!pick) return on;
        if (fence) { // the conversion has finished on the card (WAIT, no waiting)
            const uint64_t in[2] = {fence, 0};
            uint64_t last = 0;
            uint32_t n = 1;
            if (IOConnectCallScalarMethod(g_accel, 2, in, 2, &last, &n) != KERN_SUCCESS) { ++fenceWaits; return on; }
        }
        // claim it, then check WindowServer has not started writing over it (rx_scanout.h)
        __atomic_store_n(&ack->pending, pick, __ATOMIC_SEQ_CST);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        uint32_t i2, f2, p2;
        if (__atomic_load_n(&f->owner[index], __ATOMIC_SEQ_CST) != pick || !entry(pick, i2, f2, p2) || i2 != index) {
            __atomic_store_n(&ack->pending, 0ull, __ATOMIC_SEQ_CST);
            ++raced;
            return on;
        }
        if (!on) printf("  showing WindowServer's own frames from VRAM (no copies), at the Pi's swaps\n");
        on = true;
        shownMc = f->mc[index];
        flip_to(dev, shownMc);
        pending = pick;
        used = pick;
        ++frames;
        if (timed) ++late; else if (pi && atSwap) ++matched; else ++untagged;
        return on;
    }

    // Stop: WindowServer sees no heartbeat and goes back to the Pi's display.
    void close() {
        if (ack) __atomic_store_n(&ack->beat, 0ull, __ATOMIC_RELEASE);
    }
};

// desktop --scanout: the GPU reads the Pi's own scanout buffer straight out of Pi RAM
// (accelerator selector 8 names it) and copies it into the card's scanout. No virtual
// display, no ScreenCaptureKit, no CPU copies: WindowServer does no extra work. Each new
// flip is copied once, and only the cells WindowServer reports as changed; a full copy
// at least once a second repairs anything missed. Single-buffered scanout (no flips) is
// refreshed in full at --fps. --full-frames turns the damage tracking off.
// The card shows one of two VRAM surfaces and copies go into the other, flipped in at
// vertical blank, so no copy is seen half done. The hidden surface is two frames old, so
// a partial copy covers this frame's cells and the previous copy's.
int scanout_mirror(const Device &dev, double fps, double seconds, bool useDamage) {
    if (!g.aperture) return 1;
    const uint64_t rowBytes = uint64_t(g.pitch) * 4;
    // modeset puts the scanout 16 MiB into VRAM; anything else was left by a mirror that
    // was killed while it showed its second surface (freed when it exited)
    const uint64_t home = (uint64_t(dev.rd(mmMC_VM_FB_LOCATION) & 0xffff) << 24) + (16u << 20);
    if (g.scanMc != home) {
        printf("  the card showed 0x%llx, not modeset's surface: going back to 0x%llx\n",
               (unsigned long long)g.scanMc, (unsigned long long)home);
        flip_to(dev, home);
        g.scanMc = home;
    }
    uint64_t surf[2] = {home, 0};
    {
        uint64_t in[2] = {rowBytes * g.H, 0}, out[2] = {};
        uint32_t n = 1;
        if (IOConnectCallScalarMethod(g_accel, 4, in, 2, out, &n) != KERN_SUCCESS) {
            in[1] = 1; // above the CPU's aperture (snapshot cannot read it there)
            n = 1;
            if (IOConnectCallScalarMethod(g_accel, 4, in, 2, out, &n) != KERN_SUCCESS) out[0] = ~0ull;
        }
        if (out[0] != ~0ull) surf[1] = g.fbMc + out[0];
    }
    if (surf[1]) printf("  double-buffered: second surface at 0x%llx, flips at vertical blank\n",
                        (unsigned long long)surf[1]);
    else printf("  no VRAM for a second surface: copying into the shown one\n");
    unsigned shown = 0;
    bool pendingSeen = false;
    uint64_t lateFlips = 0;
    // cells the previous copy wrote (all ones: it was a full copy, or there was none)
    uint32_t prevRows[RV_DMG_ROWS];
    for (uint32_t &r : prevRows) r = ~0u;
    signal(SIGINT, on_quit);
    signal(SIGTERM, on_quit);
    // VRAM for the cursor image: 128 x 128 BGRA, rows 512 bytes apart
    constexpr uint32_t kCurSide = 128;
    uint64_t curMc = 0;
    {
        uint64_t in[2] = {kCurSide * kCurSide * 4, 0}, out[2] = {};
        uint32_t n = 1;
        if (IOConnectCallScalarMethod(g_accel, 4, in, 2, out, &n) == KERN_SUCCESS) curMc = g.fbMc + out[0];
    }
    uint64_t last[2] = {~0ull, ~0ull}, lastCur[3] = {~0ull, ~0ull, ~0ull};
    timespec start, now;
    clock_gettime(CLOCK_MONOTONIC, &start);
    const double period = 1.0 / (fps > 0 ? fps : 30);
    bool flips = false;
    uint64_t frames = 0, polls = 0, cursorImages = 0;
    // per-report window
    uint64_t wFrames = 0, wFull = 0, wBytes = 0;
    double wGpuMs = 0, lastCopy = -1, lastFull = -1, reportAt = 5, windowStart = 0;
    DamageReader damage;
    RxsFollower rxs;
    uint64_t wRxs = 0;
    bool wasRxs = false;
    uint64_t wHead = 0; // WindowServer's record count at the window's start: frames it presented
    // WindowServer publishing damage means the Pi flips between two buffers: no need to
    // refresh at --fps until the first flip shows up (that was ~460 MB/s of copies at idle).
    if (useDamage && damage.live(0)) flips = true;
    printf("Mirroring the Pi's scanout to the card%s%s; Ctrl-C to stop.\n", curMc ? " with its cursor" : "",
           useDamage ? ", changed areas only" : "");
    for (;;) {
        uint64_t v[7] = {};
        uint32_t n = 7;
        const kern_return_t kr = IOConnectCallScalarMethod(g_accel, 8, nullptr, 0, v, &n);
        if (kr != KERN_SUCCESS) {
            fprintf(stderr, "the kernel does not report the Pi's scanout (0x%x): it needs a kernel with selector 8\n", kr);
            return 1;
        }
        ++polls;
        clock_gettime(CLOCK_MONOTONIC, &now);
        const double t = double(now.tv_sec - start.tv_sec) + (now.tv_nsec - start.tv_nsec) / 1e9;
        const bool flipped = v[0] != last[0] || v[3] != last[1];
        if (flipped && frames) flips = true;
        // WindowServer's own frames in VRAM: nothing to copy. Once they stop, a whole copy of the Pi's display.
        const bool rxsOn = surf[1] && rxs.step(dev, t, g.W, g.H, g.pitch, v[0]);
        if (wasRxs && !rxsOn) {
            flip_taken(dev);
            lastCopy = lastFull = -10;
            last[0] = last[1] = ~0ull;
        }
        wasRxs = rxsOn;
        // A flipping desktop shows each new picture once; a single buffer is redrawn in place.
        if (!rxsOn && (flipped || t - lastCopy >= (flips ? 1.0 : period))) {
            const uint64_t src = v[0];
            const uint32_t sw = uint32_t(v[1]), sh = uint32_t(v[1] >> 32), spitch = uint32_t(v[2]);
            const uint32_t w = std::min(sw, g.W), h = std::min(sh, g.H);
            if (frames == 0)
                printf("  Pi scanout %ux%u pitch %u bytes at bus 0x%llx -> card %ux%u\n", sw, sh, spitch,
                       (unsigned long long)src, g.W, g.H);
            uint32_t rows[RV_DMG_ROWS] = {};
            // Every flip goes through the reader so it stays in step; a partial copy also needs a
            // same-size frame over a complete picture, and a full copy within the last second.
            const bool known = useDamage && flipped && damage.mask(t, sw, sh, rows);
            const bool partial = known && flips && frames && sw == g.W && sh == g.H && t - lastFull < 1.0;
            uint32_t copyRows[RV_DMG_ROWS];
            for (uint32_t i = 0; i < RV_DMG_ROWS; ++i) {
                copyRows[i] = partial && surf[1] ? rows[i] | prevRows[i] : rows[i];
                prevRows[i] = partial ? rows[i] : ~0u;
            }
            if (surf[1]) { // into the hidden surface, once the last flip has been taken
                if (!flip_taken(dev)) ++lateFlips;
                g.scanMc = surf[shown ^ 1];
            }
            const double ms0 = g.gpuMs;
            uint64_t bytes = 0;
            bool ok = true;
            if (!partial) {
                ok = queue_region(src, spitch, 0, 0, w, h, &bytes);
            } else {
                const uint32_t nrows = (h + RV_DMG_CELL_H - 1) / RV_DMG_CELL_H;
                const uint32_t ncols = (w + RV_DMG_CELL_W - 1) / RV_DMG_CELL_W;
                const uint32_t colMask = ncols >= 32 ? ~0u : (1u << ncols) - 1;
                for (uint32_t r = 0; ok && r < nrows;) {
                    const uint32_t m0 = copyRows[r] & colMask;
                    uint32_t r1 = r + 1;
                    while (r1 < nrows && (copyRows[r1] & colMask) == m0) ++r1; // equal rows: one band
                    for (uint32_t c = 0, m = m0; ok && m && c < 32;) {
                        if (!(m >> c & 1u)) { ++c; continue; }
                        uint32_t c1 = c;
                        while (c1 < 32 && (m >> c1 & 1u)) m &= ~(1u << c1++);
                        ok = queue_region(src, spitch, c * RV_DMG_CELL_W, r * RV_DMG_CELL_H,
                                          std::min(c1 * RV_DMG_CELL_W, w), std::min(r1 * RV_DMG_CELL_H, h), &bytes);
                        c = c1;
                    }
                    r = r1;
                }
            }
            if (!ok || !flush()) return 1;
            if (surf[1]) {
                shown ^= 1;
                flip_to(dev, surf[shown]);
                if (dev.rd(mmGRPH_UPDATE) & kSurfacePending) pendingSeen = true;
            }
            last[0] = v[0];
            last[1] = v[3];
            lastCopy = t;
            if (!partial) {
                lastFull = t;
                ++wFull;
            }
            ++frames;
            ++wFrames;
            wBytes += bytes;
            wGpuMs += g.gpuMs - ms0;
        }
        // The Pi's cursor is its own display plane: show it as the card's hardware cursor.
        if (curMc && n >= 7 && (v[4] != lastCur[0] || v[5] != lastCur[1] || v[6] != lastCur[2])) {
            const uint32_t cw = uint32_t(v[6]) & 0xffff, ch = uint32_t(v[6] >> 16) & 0xffff, cp = uint32_t(v[6] >> 32);
            const int32_t cx = int32_t(uint32_t(v[5])), cy = int32_t(uint32_t(v[5] >> 32));
            const bool show = v[4] && cw && ch && cw <= kCurSide && ch <= kCurSide && cx > -int32_t(cw) &&
                              cy > -int32_t(ch);
            if (show && (v[4] != lastCur[0] || (v[6] != lastCur[2]))) {
                // new image: copy its rows into the 128-pixel-pitched cursor surface
                const uint64_t from = g.scanMc; // packet() writes relative to the scanout surface
                g.scanMc = curMc;
                for (uint32_t r = 0; r < ch; ++r) {
                    if (g.n + 7 + 8 > kIbBytes / 4 && !flush()) return 1;
                    packet(v[4] + uint64_t(r) * cp - g.hostMc, uint64_t(r) * kCurSide * 4, cw * 4);
                }
                const bool ok = flush();
                g.scanMc = from;
                if (!ok) return 1;
                ++cursorImages;
            }
            dev.wr(mmCUR_UPDATE, 0x10000); // CURSOR_UPDATE_LOCK: the changes below land together
            if (show) {
                const uint32_t hx = cx < 0 ? uint32_t(-cx) : 0, hy = cy < 0 ? uint32_t(-cy) : 0;
                dev.wr(mmCUR_SURFACE_ADDRESS_HIGH, uint32_t(curMc >> 32));
                dev.wr(mmCUR_SURFACE_ADDRESS, uint32_t(curMc));
                dev.wr(mmCUR_SIZE, (cw - 1) << 16 | (ch - 1));
                dev.wr(mmCUR_HOT_SPOT, hx << 16 | hy);
                dev.wr(mmCUR_POSITION, uint32_t(cx < 0 ? 0 : cx) << 16 | uint32_t(cy < 0 ? 0 : cy));
                dev.wr(mmCUR_CONTROL, 1u | 2u << 8); // CURSOR_EN, 32-bit premultiplied alpha
            } else {
                dev.wr(mmCUR_CONTROL, 0);
            }
            dev.wr(mmCUR_UPDATE, 0);
            lastCur[0] = v[4];
            lastCur[1] = v[5];
            lastCur[2] = v[6];
        }
        if (!flipped || rxsOn) usleep(rxsOn ? 500 : 1000);
        if (t >= reportAt) {
            const double span = t - windowStart;
            printf("  %.1f fps (%llu full), %.1f MB/s copied, GPU copies %.2f ms each, %llu polls, %llu cursor images",
                   wFrames / span, (unsigned long long)wFull, wBytes / span / 1e6, wFrames ? wGpuMs / wFrames : 0.0,
                   (unsigned long long)polls, (unsigned long long)cursorImages);
            if (surf[1])
                printf(", flips %s, %llu late", pendingSeen ? "wait for vblank" : "show no pending bit",
                       (unsigned long long)lateFlips);
            if (damage.f && wHead && damage.used >= wHead)
                printf(", Pi presented %.1f fps", (damage.used - wHead) / span);
            if (rxs.frames > wRxs || rxsOn)
                printf(", WindowServer's own frames %.1f fps (%llu at the Pi's swap, %llu at once, %llu after 100 ms, "
                       "%llu lost a race, %llu fence waits)", (rxs.frames - wRxs) / span,
                       (unsigned long long)rxs.matched, (unsigned long long)rxs.untagged, (unsigned long long)rxs.late,
                       (unsigned long long)rxs.raced, (unsigned long long)rxs.fenceWaits);
            wRxs = rxs.frames;
            wHead = damage.used;
            printf("\n");
            fflush(stdout);
            wFrames = wFull = wBytes = 0;
            wGpuMs = 0;
            windowStart = t;
            reportAt = t + 5;
        }
        if (g_quit || (seconds > 0 && t >= seconds)) {
            dev.wr(mmCUR_CONTROL, 0);
            rxs.close();
            if (rxsOn) { // WindowServer's picture onto modeset's surface: its buffers may go away
                flip_taken(dev);
                g.scanMc = home;
                for (uint64_t off = 0, total = uint64_t(g.H) * rowBytes; off < total; off += kPiece) {
                    if (g.n + 7 + 8 > kIbBytes / 4 && !flush()) break;
                    packet(rxs.shownMc + off - g.hostMc, off, uint32_t(std::min<uint64_t>(kPiece, total - off)));
                }
                flush();
                flip_to(dev, home);
                flip_taken(dev);
                return 0;
            }
            if (shown) { // leave the picture on modeset's surface: the second one is freed at exit
                flip_taken(dev);
                g.scanMc = home; // VRAM to VRAM: the shown surface into modeset's
                for (uint64_t off = 0, total = uint64_t(g.H) * rowBytes; off < total; off += kPiece) {
                    if (g.n + 7 + 8 > kIbBytes / 4 && !flush()) break;
                    packet(surf[1] + off - g.hostMc, off, uint32_t(std::min<uint64_t>(kPiece, total - off)));
                }
                flush();
                flip_to(dev, home);
                flip_taken(dev);
            }
            return 0;
        }
    }
}
} // namespace dmadesk

#else
int host_test(int) { die("needs macOS"); }
void open_hardware(Device &) { die("hardware access needs macOS; use --rom FILE"); }
void hand_off(const pectin::amdgpu::Handoff &) { die("needs macOS"); }
int client_run_kernel(const char *, const char *) { die("needs macOS"); }
#endif

void load_rom(Device &dev, const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) die("cannot open %s: %s", path, strerror(errno));
    uint8_t buf[4096];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) dev.rom.insert(dev.rom.end(), buf, buf + n);
    fclose(f);
    dev.offline = true;
}

// ---------------------------------------------------------------------------
// ROM helpers
// ---------------------------------------------------------------------------
struct Rom {
    const std::vector<uint8_t> &b;
    uint8_t u8(uint32_t at) const { return at < b.size() ? b[at] : 0; }
    uint16_t u16(uint32_t at) const { return uint16_t(u8(at) | u8(at + 1) << 8); }
    uint32_t u32(uint32_t at) const { return u16(at) | uint32_t(u16(at + 2)) << 16; }
};

struct Connector {
    uint16_t objectId = 0;    // full connector object id (type | enum | id)
    uint16_t deviceTag = 0;   // ATOM_DEVICE_*_SUPPORT
    uint16_t encoderEnum = 0; // full encoder object id
    uint8_t i2cLine = 0;      // ATOM_I2C_ID_CONFIG_ACCESS byte, 0 = none
    bool hasI2c = false;
    int hpd = -1;             // AMDGPU_HPD_1..6 as 0..5, -1 = none
    uint8_t id() const { return objectId & 0xff; }
    uint8_t encoderId() const { return encoderEnum & 0xff; }
    bool linkb() const { return ((encoderEnum >> 8) & 0xf) == 2; }
};

int hpd_from_gpio(const Device &dev, atom::Context *ctx, uint8_t gpioId) {
    Rom rom{dev.rom};
    uint16_t at = 0, size = 0;
    if (!atom::data_table(ctx, kGPIO_Pin_LUT, &at, &size, nullptr, nullptr)) return -1;
    for (uint32_t p = at + 4u; p + 4 <= uint32_t(at) + size; p += 4) {
        if (rom.u8(p + 3) != gpioId) continue;
        if (rom.u16(p) != mmDC_GPIO_HPD_A) return -1;
        switch (rom.u8(p + 2)) { // ucGpioPinBitShift
        case 0: return 0;
        case 8: return 1;
        case 16: return 2;
        case 24: return 3;
        case 26: return 4;
        case 28: return 5;
        default: return -1;
        }
    }
    return -1;
}

// amdgpu_atombios_get_connector_info_from_object_table(), without routers.
std::vector<Connector> connectors(const Device &dev, atom::Context *ctx) {
    std::vector<Connector> out;
    Rom rom{dev.rom};
    uint16_t base = 0;
    uint8_t frev = 0, crev = 0;
    if (!atom::data_table(ctx, kObject_Header, &base, nullptr, &frev, &crev) || crev < 2) return out;
    const uint16_t deviceSupport = rom.u16(base + 4);
    const uint32_t conTable = base + rom.u16(base + 6);
    const uint32_t encTable = base + rom.u16(base + 10);
    const uint32_t pathTable = base + rom.u16(base + 14);
    const uint8_t paths = rom.u8(pathTable);
    uint32_t path = pathTable + 4;
    for (unsigned i = 0; i < paths; ++i) {
        const uint16_t tag = rom.u16(path), size = rom.u16(path + 2), conObj = rom.u16(path + 4);
        const uint32_t here = path;
        path += size;
        if (!(deviceSupport & tag) || (tag & ATOM_DEVICE_TV_CV_SUPPORT) || size < 8) continue;
        Connector c;
        c.objectId = conObj;
        c.deviceTag = tag;
        for (unsigned j = 0; j < (size - 8u) / 2u; ++j) {
            const uint16_t obj = rom.u16(here + 8 + 2 * j);
            if (((obj >> 12) & 0xf) != GRAPH_OBJECT_TYPE_ENCODER) continue;
            for (unsigned k = 0; k < rom.u8(encTable); ++k)
                if (rom.u16(encTable + 4 + 8 * k) == obj) c.encoderEnum = obj;
        }
        for (unsigned j = 0; j < rom.u8(conTable); ++j) {
            const uint32_t object = conTable + 4 + 8 * j;
            if (rom.u16(object) != conObj) continue;
            uint32_t rec = base + rom.u16(object + 4);
            for (unsigned guard = 0; guard < 64; ++guard) {
                const uint8_t type = rom.u8(rec), len = rom.u8(rec + 1);
                if (!len || !type || type > ATOM_MAX_OBJECT_RECORD_NUMBER) break;
                if (type == ATOM_I2C_RECORD_TYPE) {
                    c.i2cLine = rom.u8(rec + 2);
                    c.hasI2c = true;
                } else if (type == ATOM_HPD_INT_RECORD_TYPE) {
                    c.hpd = hpd_from_gpio(dev, ctx, rom.u8(rec + 2));
                }
                rec += len;
            }
            break;
        }
        out.push_back(c);
    }
    return out;
}

// ---------------------------------------------------------------------------
// Command table helpers
// ---------------------------------------------------------------------------
struct Args {
    uint32_t ps[16] = {};
    uint8_t *bytes() { return reinterpret_cast<uint8_t *>(ps); }
    void u8(unsigned at, uint8_t v) { bytes()[at] = v; }
    void u16(unsigned at, uint16_t v) { memcpy(bytes() + at, &v, 2); }
    void u32(unsigned at, uint32_t v) { memcpy(bytes() + at, &v, 4); }
    uint8_t get8(unsigned at) { return bytes()[at]; }
    uint32_t get32(unsigned at) {
        uint32_t v;
        memcpy(&v, bytes() + at, 4);
        return v;
    }
};

const char *command_name(int index) {
    switch (index) {
    case kDIGxEncoderControl: return "DIGxEncoderControl";
    case kSetPixelClock: return "SetPixelClock";
    case kEnableDispPowerGating: return "EnableDispPowerGating";
    case kEnableScaler: return "EnableScaler";
    case kBlankCRTC: return "BlankCRTC";
    case kEnableCRTC: return "EnableCRTC";
    case kSetCRTC_OverScan: return "SetCRTC_OverScan";
    case kSelectCRTC_Source: return "SelectCRTC_Source";
    case kUpdateCRTC_DoubleBufferRegisters: return "UpdateCRTC_DoubleBufferRegisters";
    case kSetDCEClock: return "SetDCEClock";
    case kSetCRTC_UsingDTDTiming: return "SetCRTC_UsingDTDTiming";
    case kProcessI2cChannelTransaction: return "ProcessI2cChannelTransaction";
    case kDIG1TransmitterControl: return "UNIPHYTransmitterControl";
    default: return "?";
    }
}

bool verbose = false;

int run(atom::Context *ctx, int index, Args &a) {
    uint8_t frev = 0, crev = 0;
    if (!atom::command_revision(ctx, index, &frev, &crev)) {
        printf("  %s: not in this VBIOS, skipped\n", command_name(index));
        return -1;
    }
    const int r = atom::execute_table(ctx, index, a.ps, 16);
    if (verbose || r || atom::errors(ctx))
        printf("  %s v%u.%u -> %s (%u tables, %u problems)\n", command_name(index), frev, crev, r ? "FAILED" : "ok",
               atom::tables_run(ctx), atom::errors(ctx));
    return r;
}

uint8_t command_crev(atom::Context *ctx, int index) {
    uint8_t frev = 0, crev = 0;
    return atom::command_revision(ctx, index, &frev, &crev) ? crev : 0;
}

// ---------------------------------------------------------------------------
// EDID over the VBIOS's hardware-assisted I2C (amdgpu_atombios_i2c_xfer)
// ---------------------------------------------------------------------------
bool i2c(atom::Context *ctx, uint8_t line, uint8_t flags, uint8_t reg, uint8_t count) {
    Args a;
    a.u8(0, 50);           // ucI2CSpeed, kHz
    a.u8(1, reg);          // ucRegIndex
    a.u16(2, 0);           // lpI2CDataOut
    a.u8(4, flags);        // ucFlag
    a.u8(5, count);        // ucTransBytes
    a.u8(6, 0x50 << 1);    // ucSlaveAddr
    a.u8(7, line);         // ucLineNumber
    atom::execute_table(ctx, kProcessI2cChannelTransaction, a.ps, 16);
    return a.get8(1) == HW_ASSISTED_I2C_STATUS_SUCCESS; // ucStatus shares the byte with ucRegIndex
}

bool read_edid(atom::Context *ctx, const Connector &c, uint8_t edid[128]) {
    if (!c.hasI2c || !command_crev(ctx, kProcessI2cChannelTransaction)) return false;
    if (!i2c(ctx, c.i2cLine, HW_I2C_WRITE, 0, 0)) return false;
    if (!i2c(ctx, c.i2cLine, HW_I2C_READ, 0, 128)) return false;
    uint32_t bytes = 0;
    const uint8_t *scratch = atom::scratch(ctx, &bytes);
    if (bytes < 128) return false;
    memcpy(edid, scratch, 128);
    static const uint8_t header[8] = {0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0};
    uint8_t sum = 0;
    for (int i = 0; i < 128; ++i) sum = uint8_t(sum + edid[i]);
    return !memcmp(edid, header, 8) && sum == 0;
}

// ---------------------------------------------------------------------------
// Modes
// ---------------------------------------------------------------------------
struct Mode {
    uint32_t clock; // kHz
    uint16_t hdisplay, hsync_start, hsync_end, htotal;
    uint16_t vdisplay, vsync_start, vsync_end, vtotal;
    bool nhsync, nvsync;
};
constexpr Mode k1080p = {148500, 1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125, false, false};
constexpr Mode k720p = {74250, 1280, 1390, 1430, 1650, 720, 725, 730, 750, false, false};
constexpr Mode k1024x768 = {65000, 1024, 1048, 1184, 1344, 768, 771, 777, 806, true, true};

bool edid_preferred(const uint8_t *e, Mode &m) {
    const uint8_t *d = e + 54;
    const uint32_t clock = (d[0] | d[1] << 8) * 10u;
    if (!clock) return false;
    const uint16_t hact = uint16_t(d[2] | (d[4] & 0xf0) << 4), hbl = uint16_t(d[3] | (d[4] & 0x0f) << 8);
    const uint16_t vact = uint16_t(d[5] | (d[7] & 0xf0) << 4), vbl = uint16_t(d[6] | (d[7] & 0x0f) << 8);
    const uint16_t hso = uint16_t(d[8] | (d[11] & 0xc0) << 2), hsw = uint16_t(d[9] | (d[11] & 0x30) << 4);
    const uint16_t vso = uint16_t((d[10] >> 4) | (d[11] & 0x0c) << 2), vsw = uint16_t((d[10] & 0x0f) | (d[11] & 0x03) << 4);
    if (d[17] & 0x80) return false; // interlaced
    m = {clock,
         hact, uint16_t(hact + hso), uint16_t(hact + hso + hsw), uint16_t(hact + hbl),
         vact, uint16_t(vact + vso), uint16_t(vact + vso + vsw), uint16_t(vact + vbl),
         !(d[17] & 0x02), !(d[17] & 0x04)};
    return true;
}

void print_mode(const char *label, const Mode &m) {
    printf("%s %ux%u, %.2f MHz, %.2f Hz, %chsync %cvsync\n", label, m.hdisplay, m.vdisplay, m.clock / 1000.0,
           m.clock * 1000.0 / (double(m.htotal) * m.vtotal), m.nhsync ? '-' : '+', m.nvsync ? '-' : '+');
}

void print_edid(const uint8_t *e) {
    const char vendor[4] = {char('@' + ((e[8] >> 2) & 0x1f)), char('@' + (((e[8] & 3) << 3) | (e[9] >> 5))),
                            char('@' + (e[9] & 0x1f)), 0};
    char name[14] = {};
    for (int b = 54; b <= 108; b += 18)
        if (!e[b] && !e[b + 1] && e[b + 3] == 0xfc)
            for (int i = 0; i < 13 && e[b + 5 + i] != '\n'; ++i) name[i] = char(e[b + 5 + i]);
    printf("    EDID %u.%u, %s %s, product 0x%04x\n", e[18], e[19], vendor, name, e[10] | e[11] << 8);
    Mode m;
    if (edid_preferred(e, m)) print_mode("    preferred:", m);
}

// ---------------------------------------------------------------------------
// Mode set (dce_v11_0.c legacy path, CRTC 0)
// ---------------------------------------------------------------------------
struct Plan {
    Connector con;
    Mode mode;
    uint8_t crtc = 0;
    uint8_t encoderMode = ATOM_ENCODER_MODE_DVI;
    int dig = 0;
    uint8_t pll = 0;
    uint64_t fbOffset = 16u << 20; // VRAM offset of the scanout surface
};

int pick_dig(const Connector &c) { // dce_v11_0_pick_dig_encoder
    switch (c.encoderId()) {
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY: return c.linkb() ? 1 : 0;
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY1: return c.linkb() ? 3 : 2;
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY2: return c.linkb() ? 5 : 4;
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY3: return 6;
    default: return -1;
    }
}
uint8_t pick_pll(const Connector &c) { // dce_v11_0_pick_pll, Polaris branch
    switch (c.encoderId()) {
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY: return ATOM_COMBOPHY_PLL0 + (c.linkb() ? 1 : 0);
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY1: return ATOM_COMBOPHY_PLL0 + (c.linkb() ? 3 : 2);
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY2: return ATOM_COMBOPHY_PLL0 + (c.linkb() ? 5 : 4);
    default: return 0xff;
    }
}
uint8_t phy_id(const Connector &c) { // ATOM_PHY_ID_UNIPHYA..G
    switch (c.encoderId()) {
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY: return c.linkb() ? 1 : 0;
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY1: return c.linkb() ? 3 : 2;
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY2: return c.linkb() ? 5 : 4;
    case ENCODER_OBJECT_ID_INTERNAL_UNIPHY3: return 6;
    default: return 0;
    }
}

int transmitter(atom::Context *ctx, const Plan &p, uint8_t action) { // DIG_TRANSMITTER_CONTROL_PARAMETERS_V1_6
    if (command_crev(ctx, kDIG1TransmitterControl) != 6) {
        printf("  UNIPHYTransmitterControl revision %u is not supported (need 1.6)\n",
               command_crev(ctx, kDIG1TransmitterControl));
        return -1;
    }
    Args a;
    a.u8(0, phy_id(p.con));
    a.u8(1, action);
    a.u8(2, p.encoderMode);                                         // ucDigMode
    a.u8(3, 4);                                                     // ucLaneNum: single link
    a.u32(4, p.mode.clock / 10);                                    // ulSymClock, 10 kHz
    a.u8(8, p.con.hpd >= 0 ? uint8_t(p.con.hpd + 1) : 0);           // ucHPDSel
    a.u8(9, uint8_t(1u << (action == ATOM_TRANSMITTER_ACTION_INIT ? 0 : p.dig))); // ucDigEncoderSel
    a.u8(10, p.con.id());                                           // ucConnObjId
    return run(ctx, kDIG1TransmitterControl, a);
}

int dig_encoder(atom::Context *ctx, const Plan &p, uint8_t action) { // DIG_ENCODER_CONTROL_PARAMETERS_V5
    if (command_crev(ctx, kDIGxEncoderControl) != 5) {
        printf("  DIGxEncoderControl revision %u is not supported (need 1.5)\n", command_crev(ctx, kDIGxEncoderControl));
        return -1;
    }
    Args a;
    a.u8(0, uint8_t(p.dig));
    a.u8(1, action);
    if (action == ATOM_ENCODER_CMD_SETUP) { // ENCODER_STREAM_SETUP_PARAMETERS_V5
        a.u8(2, p.encoderMode);
        a.u8(3, 4);
        a.u32(4, p.mode.clock / 10);
        a.u8(8, PANEL_8BIT_PER_COLOR);
        a.u8(9, 0);
    } else if (action == ATOM_ENCODER_CMD_SETUP_PANEL_MODE) {
        a.u8(2, 0); // DP_PANEL_MODE_EXTERNAL_DP_MODE
    }
    return run(ctx, kDIGxEncoderControl, a);
}

int crtc_cmd(atom::Context *ctx, int index, uint8_t crtc, uint8_t value) {
    Args a;
    a.u8(0, crtc);
    a.u8(1, value);
    return run(ctx, index, a);
}

int set_dce_clock(atom::Context *ctx, uint32_t freq10k, uint8_t type, uint8_t src, uint32_t *actual) {
    Args a;
    a.u32(0, freq10k);
    a.u8(4, type);
    a.u8(5, src);
    const int r = run(ctx, kSetDCEClock, a);
    if (actual) *actual = a.get32(0);
    return r;
}

void load_lut(const Device &d, uint32_t o) { // dce_v11_0_crtc_load_lut with an identity ramp
    d.mask(mmINPUT_CSC_CONTROL + o, 0x3, 0);
    d.mask(mmPRESCALE_GRPH_CONTROL + o, 0, 0x10);
    d.mask(mmINPUT_GAMMA_CONTROL + o, 0x1, 0);
    d.wr(mmDC_LUT_CONTROL + o, 0);
    d.wr(mmDC_LUT_BLACK_OFFSET_BLUE + o, 0);
    d.wr(mmDC_LUT_BLACK_OFFSET_GREEN + o, 0);
    d.wr(mmDC_LUT_BLACK_OFFSET_RED + o, 0);
    d.wr(mmDC_LUT_WHITE_OFFSET_BLUE + o, 0xffff);
    d.wr(mmDC_LUT_WHITE_OFFSET_GREEN + o, 0xffff);
    d.wr(mmDC_LUT_WHITE_OFFSET_RED + o, 0xffff);
    d.wr(mmDC_LUT_RW_MODE + o, 0);
    d.wr(mmDC_LUT_WRITE_EN_MASK + o, 0x7);
    d.wr(mmDC_LUT_RW_INDEX + o, 0);
    for (uint32_t i = 0; i < 256; ++i) {
        const uint32_t v = (i << 8 | i) & 0xffc0; // 16-bit gamma entry, as drm's linear table
        d.wr(mmDC_LUT_30_COLOR + o, (v << 14) | (v << 4) | (v >> 6));
    }
    d.mask(mmDEGAMMA_CONTROL + o, 0x3 | 0x300 | 0x3000, 0);
    d.mask(mmGAMUT_REMAP_CONTROL + o, 0x3, 0);
    d.mask(mmREGAMMA_CONTROL + o, 0x7, 0);
    d.mask(mmOUTPUT_CSC_CONTROL + o, 0x7, 0);
    d.wr(mmDENORM_CONTROL + o, 0);
    d.mask(mmALPHA_CONTROL + o, 0, 0x2);
}

// Linear surfaces need a 256-byte-aligned pitch (amdgpu_align_pitch: 64 px at 4 bytes per pixel).
// The hardware ignores the low bits of GRPH_PITCH, so an unaligned width such as 1366 slants the image.
uint32_t pitch_px(const Mode &m) { return (uint32_t(m.hdisplay) + 63u) & ~63u; }

void vga_enable(const Device &d, uint8_t crtc, bool on) {
    const uint32_t reg = mmD1VGA_CONTROL + 2u * crtc;
    d.wr(reg, (d.rd(reg) & ~1u) | (on ? 1u : 0u));
}

uint64_t fb_base(const Device &d) { return uint64_t(d.rd(mmMC_VM_FB_LOCATION) & 0xffff) << 24; }

void set_base(const Device &d, const Plan &p) { // dce_v11_0_crtc_do_set_base, linear XRGB8888
    const uint32_t o = kCrtcOffset[p.crtc];
    const uint64_t surface = fb_base(d) + p.fbOffset;
    const uint32_t format = (2u << 0) | (0u << 8); // GRPH_DEPTH 32 bpp, GRPH_FORMAT ARGB8888, linear
    vga_enable(d, p.crtc, false);
    d.mask(mmGRPH_FLIP_CONTROL + o, 0x1, 0);
    d.wr(mmGRPH_PRIMARY_SURFACE_ADDRESS_HIGH + o, uint32_t(surface >> 32));
    d.wr(mmGRPH_SECONDARY_SURFACE_ADDRESS_HIGH + o, uint32_t(surface >> 32));
    d.wr(mmGRPH_PRIMARY_SURFACE_ADDRESS + o, uint32_t(surface) & 0xffffff00u);
    d.wr(mmGRPH_SECONDARY_SURFACE_ADDRESS + o, uint32_t(surface) & 0xffffff00u);
    d.wr(mmGRPH_CONTROL + o, format);
    d.wr(mmGRPH_SWAP_CNTL + o, 0);
    d.mask(mmGRPH_LUT_10BIT_BYPASS + o, 0x100, 0);
    d.wr(mmGRPH_SURFACE_OFFSET_X + o, 0);
    d.wr(mmGRPH_SURFACE_OFFSET_Y + o, 0);
    d.wr(mmGRPH_X_START + o, 0);
    d.wr(mmGRPH_Y_START + o, 0);
    d.wr(mmGRPH_X_END + o, p.mode.hdisplay);
    d.wr(mmGRPH_Y_END + o, p.mode.vdisplay);
    d.wr(mmGRPH_PITCH + o, pitch_px(p.mode));
    d.wr(mmGRPH_ENABLE + o, 1);
    d.wr(mmLB_DESKTOP_HEIGHT + o, p.mode.vdisplay);
    d.wr(mmVIEWPORT_START + o, 0);
    d.wr(mmVIEWPORT_SIZE + o, uint32_t(p.mode.hdisplay) << 16 | ((p.mode.vdisplay + 1u) & ~1u));
    d.wr(mmCRTC_MASTER_UPDATE_MODE + o, 0);
    printf("  surface at MC 0x%llx (VRAM +%llu MiB), pitch %u px\n", (unsigned long long)surface,
           (unsigned long long)(p.fbOffset >> 20), pitch_px(p.mode));
}

void line_buffer(const Device &d, const Plan &p) { // dce_v11_0_line_buffer_adjust
    const uint32_t o = kCrtcOffset[p.crtc];
    const uint32_t memCfg = p.mode.hdisplay < 1920 ? 1 : p.mode.hdisplay < 2560 ? 2 : 0;
    const uint32_t alloc = p.mode.hdisplay < 2560 ? 2 : 4;
    d.mask(mmLB_MEMORY_CTRL + o, 0x300000, memCfg << 20);
    d.mask(mmPIPE0_DMIF_BUFFER_CONTROL + p.crtc, 0x7, alloc);
    for (int i = 0; i < 100000; ++i)
        if (d.rd(mmPIPE0_DMIF_BUFFER_CONTROL + p.crtc) & 0x10) return;
    printf("  warning: DMIF buffer allocation did not complete\n");
}

void flush_hdp(const Device &d) {
    d.wr(mmHDP_MEM_COHERENCY_FLUSH_CNTL, 1);
    (void)d.rd(mmHDP_MEM_COHERENCY_FLUSH_CNTL);
}

void draw_pattern(const Device &d, const Plan &p) {
    const uint32_t w = p.mode.hdisplay, h = p.mode.vdisplay, pitch = pitch_px(p.mode);
    if (p.fbOffset + uint64_t(pitch) * h * 4 > d.vramSize) die("framebuffer does not fit in the VRAM aperture");
    auto *fb = reinterpret_cast<volatile uint32_t *>(d.vram + p.fbOffset);
    static const uint32_t bars[8] = {0xffffff, 0xffff00, 0x00ffff, 0x00ff00, 0xff00ff, 0xff0000, 0x0000ff, 0x000000};
    std::vector<uint32_t> row(w);
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            uint32_t c;
            if (x < 4 || y < 4 || x >= w - 4 || y >= h - 4) c = 0xffffff;              // border
            else if (y < h * 2 / 3) c = bars[x * 8 / w];                              // colour bars
            else if (y < h * 5 / 6) { const uint32_t v = x * 255 / (w - 1); c = v << 16 | v << 8 | v; } // ramp
            else c = ((x / 32 + y / 32) & 1) ? 0xffffff : 0x000000;                  // checkerboard
            row[x] = 0xff000000u | c;
        }
        for (uint32_t x = 0; x < w; ++x) fb[uint64_t(y) * pitch + x] = row[x];
    }
    flush_hdp(d);
    printf("  drew a %ux%u test pattern\n", w, h);
}

void report_crtc(const Device &d, uint8_t crtc) {
    const uint32_t o = kCrtcOffset[crtc];
    const uint32_t f0 = d.rd(mmCRTC_STATUS_FRAME_COUNT + o);
    usleep(100000);
    const uint32_t f1 = d.rd(mmCRTC_STATUS_FRAME_COUNT + o);
    printf("  CRTC%u: CONTROL=0x%08x BLANK=0x%08x H_TOTAL=%u V_TOTAL=%u GRPH_ENABLE=%u frames +%u in 100 ms\n", crtc,
           d.rd(mmCRTC_CONTROL + o), d.rd(mmCRTC_BLANK_CONTROL + o), d.rd(mmCRTC_H_TOTAL + o) + 1,
           d.rd(mmCRTC_V_TOTAL + o) + 1, d.rd(mmGRPH_ENABLE + o) & 1, f1 - f0);
}

int modeset(const Device &d, atom::Context *ctx, Plan &p) {
    const uint8_t pixCrev = command_crev(ctx, kSetPixelClock);
    if (pixCrev != 7) {
        printf("SetPixelClock revision 1.%u is not supported yet (this path needs 1.7)\n", pixCrev);
        return 1;
    }
    p.dig = pick_dig(p.con);
    p.pll = pick_pll(p.con);
    if (p.dig < 0 || p.pll == 0xff) {
        printf("connector's encoder 0x%02x is not a UNIPHY\n", p.con.encoderId());
        return 1;
    }
    const uint32_t o = kCrtcOffset[p.crtc];
    printf("Mode set on CRTC%u: DIG%d, PHY %u, PLL %u, %s\n", p.crtc, p.dig, phy_id(p.con), p.pll,
           p.encoderMode == ATOM_ENCODER_MODE_HDMI ? "HDMI" : "DVI (TMDS)");
    print_mode("  mode", p.mode);

    // hw_init: disable VGA rendering, init the PHYs, set the display engine clocks.
    d.mask(mmVGA_HDP_CONTROL, 0, 0x10);
    d.mask(mmVGA_RENDER_CONTROL, 0x30000, 0);
    Args a;
    a.u8(1, ATOM_INIT);
    run(ctx, kEnableDispPowerGating, a);
    transmitter(ctx, p, ATOM_TRANSMITTER_ACTION_INIT);
    Rom rom{d.rom};
    uint16_t fwi = 0;
    uint32_t dispclk = 0;
    if (atom::data_table(ctx, kFirmwareInfo, &fwi, nullptr, nullptr, nullptr)) dispclk = rom.u32(fwi + 40u);
    if (!dispclk) dispclk = 60000;
    uint32_t actual = 0;
    set_dce_clock(ctx, dispclk, DCE_CLOCK_TYPE_DISPCLK, ATOM_GCK_DFS, &actual);
    printf("  DISPCLK %u MHz requested, %u MHz set\n", dispclk / 100, actual / 100);
    set_dce_clock(ctx, 0, DCE_CLOCK_TYPE_DPREFCLK, ATOM_GCK_DFS, nullptr);
    if (p.con.hpd >= 0) d.mask(mmDC_HPD_CONTROL + kHpdOffset[p.con.hpd], 0, 0x10000000);

    // encoder prepare: route the DIG to the CRTC.
    Args src;
    src.u8(0, p.crtc);
    src.u8(1, kAsicIntDig[p.dig]);
    src.u8(2, p.encoderMode);
    src.u8(3, PANEL_8BIT_PER_COLOR); // v1.3 ucDstBpc; ignored by v1.2
    run(ctx, kSelectCRTC_Source, src);

    // crtc prepare: ungate, lock double-buffered registers, CRTC off.
    crtc_cmd(ctx, kEnableDispPowerGating, p.crtc, ATOM_DISABLE);
    crtc_cmd(ctx, kUpdateCRTC_DoubleBufferRegisters, p.crtc, ATOM_ENABLE);
    crtc_cmd(ctx, kEnableCRTC, p.crtc, ATOM_DISABLE);

    // crtc mode_set: pixel clock, timing, surface, no overscan or scaling.
    Args pix; // PIXEL_CLOCK_PARAMETERS_V7
    pix.u32(0, p.mode.clock * 10);
    pix.u8(4, p.pll);
    pix.u8(5, p.con.encoderId());
    pix.u8(6, p.encoderMode);
    pix.u8(7, 0);
    pix.u8(8, p.crtc);
    pix.u8(9, 0);
    run(ctx, kSetPixelClock, pix);
    Args t; // SET_CRTC_USING_DTD_TIMING_PARAMETERS
    t.u16(0, p.mode.hdisplay);
    t.u16(2, uint16_t(p.mode.htotal - p.mode.hdisplay));
    t.u16(4, p.mode.vdisplay);
    t.u16(6, uint16_t(p.mode.vtotal - p.mode.vdisplay));
    t.u16(8, uint16_t(p.mode.hsync_start - p.mode.hdisplay));
    t.u16(10, uint16_t(p.mode.hsync_end - p.mode.hsync_start));
    t.u16(12, uint16_t(p.mode.vsync_start - p.mode.vdisplay));
    t.u16(14, uint16_t(p.mode.vsync_end - p.mode.vsync_start));
    t.u16(16, uint16_t((p.mode.nvsync ? ATOM_VSYNC_POLARITY : 0) | (p.mode.nhsync ? ATOM_HSYNC_POLARITY : 0)));
    t.u8(20, p.crtc);
    run(ctx, kSetCRTC_UsingDTDTiming, t);
    set_base(d, p);
    line_buffer(d, p);
    Args os; // SET_CRTC_OVERSCAN_PARAMETERS: all borders zero
    os.u8(8, p.crtc);
    run(ctx, kSetCRTC_OverScan, os);
    crtc_cmd(ctx, kEnableScaler, p.crtc, 0); // ATOM_SCALER_DISABLE
    d.mask(mmCUR_CONTROL + o, 0x1, 0);        // hide the cursor

    // encoder mode_set: transmitter off, progressive line buffer.
    transmitter(ctx, p, ATOM_TRANSMITTER_ACTION_DISABLE);
    d.mask(mmLB_DATA_FORMAT + o, 0x8, 0);

    draw_pattern(d, p);

    // crtc commit: CRTC on, unblank, LUT, unlock.
    crtc_cmd(ctx, kEnableCRTC, p.crtc, ATOM_ENABLE);
    vga_enable(d, p.crtc, true);
    crtc_cmd(ctx, kBlankCRTC, p.crtc, ATOM_DISABLE);
    vga_enable(d, p.crtc, false);
    load_lut(d, o);
    crtc_cmd(ctx, kUpdateCRTC_DoubleBufferRegisters, p.crtc, ATOM_DISABLE);

    // encoder commit: DIG stream setup, panel mode, transmitter on.
    dig_encoder(ctx, p, ATOM_ENCODER_CMD_SETUP);
    dig_encoder(ctx, p, ATOM_ENCODER_CMD_SETUP_PANEL_MODE);
    transmitter(ctx, p, ATOM_TRANSMITTER_ACTION_ENABLE);

    report_crtc(d, p.crtc);
    return 0;
}

int disable(const Device &d, atom::Context *ctx, Plan &p) {
    p.dig = pick_dig(p.con);
    transmitter(ctx, p, ATOM_TRANSMITTER_ACTION_DISABLE);
    vga_enable(d, p.crtc, true);
    crtc_cmd(ctx, kBlankCRTC, p.crtc, ATOM_ENABLE);
    vga_enable(d, p.crtc, false);
    crtc_cmd(ctx, kEnableCRTC, p.crtc, ATOM_DISABLE);
    d.wr(mmGRPH_ENABLE + kCrtcOffset[p.crtc], 0);
    report_crtc(d, p.crtc);
    return 0;
}

// ---------------------------------------------------------------------------
// Video playback into the live scanout surface
// ---------------------------------------------------------------------------
struct Video {
    const char *path = nullptr;
    uint32_t w = 480, h = 360;
    double fps = 30;
    bool mono = true; // 1 bit per pixel, MSB first (ffmpeg -pix_fmt monob); else 8-bit gray
    double seconds = 0; // desktop: stop after this long (0: until Ctrl-C)
};

volatile sig_atomic_t g_stop = 0;
void on_sigint(int) { g_stop = 1; }

void fill_black(const Device &d, volatile uint32_t *fb, uint32_t W, uint32_t H, uint32_t pitch) {
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) fb[uint64_t(y) * pitch + x] = 0xff000000u;
    flush_hdp(d);
}

uint64_t now_ns() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
}

// Plays raw frames into whatever CRTC 0 is scanning out now (set up by 'modeset').
// Each source row is scaled by an integer factor, centred, and written only when it changed.
struct Scanout {
    uint32_t W, H, pitch;
    volatile uint32_t *fb;
};

// The surface CRTC 0 scans out now (set up by 'modeset').
Scanout current_scanout(const Device &d) {
    const uint32_t W = d.rd(mmGRPH_X_END), H = d.rd(mmGRPH_Y_END), pitch = d.rd(mmGRPH_PITCH);
    const uint64_t surface = (uint64_t(d.rd(mmGRPH_PRIMARY_SURFACE_ADDRESS_HIGH)) << 32 |
                              d.rd(mmGRPH_PRIMARY_SURFACE_ADDRESS)) - fb_base(d);
    if (!(d.rd(mmGRPH_ENABLE) & 1) || !W || !H || pitch < W) die("CRTC 0 is not scanning out; run 'modeset' first");
    if (surface + uint64_t(pitch) * H * 4 > d.vramSize) die("scanout surface is outside the VRAM aperture");
    return {W, H, pitch, reinterpret_cast<volatile uint32_t *>(d.vram + surface)};
}

int play(const Device &d, const Video &v) {
    const Scanout so = current_scanout(d);
    const uint32_t W = so.W, H = so.H, pitch = so.pitch;
    const uint32_t scale = std::min(W / v.w, H / v.h);
    if (!scale) die("video %ux%u is larger than the %ux%u screen", v.w, v.h, W, H);
    const uint32_t ox = (W - v.w * scale) / 2, oy = (H - v.h * scale) / 2;
    FILE *f = strcmp(v.path, "-") ? fopen(v.path, "rb") : stdin;
    if (!f) die("cannot open %s: %s", v.path, strerror(errno));
    const size_t frameBytes = v.mono ? size_t(v.w + 7) / 8 * v.h : size_t(v.w) * v.h;
    const size_t rowBytes = frameBytes / v.h;
    std::vector<uint8_t> frame(frameBytes), prev(frameBytes, 0xa5);
    std::vector<uint32_t> line(size_t(v.w) * scale);
    volatile uint32_t *fb = so.fb;

    fill_black(d, fb, W, H, pitch);
    signal(SIGINT, on_sigint); // Ctrl-C: stop after this frame and leave the screen black
    signal(SIGTERM, on_sigint);
    printf("Playing %ux%u %s video at %gx scale (%ux%u screen), %g fps\n", v.w, v.h, v.mono ? "1-bit" : "gray", double(scale),
           W, H, v.fps);

    const uint64_t period = uint64_t(1e9 / v.fps), start = now_ns();
    uint64_t frames = 0, dropped = 0, rowsWritten = 0;
    while (!g_stop && fread(frame.data(), 1, frameBytes, f) == frameBytes) {
        const uint64_t due = start + frames * period;
        ++frames;
        if (now_ns() > due + period) { // more than a frame late: skip drawing this one
            ++dropped;
            continue;
        }
        for (uint32_t sy = 0; sy < v.h; ++sy) {
            const uint8_t *src = frame.data() + size_t(sy) * rowBytes;
            if (!memcmp(src, prev.data() + size_t(sy) * rowBytes, rowBytes)) continue;
            for (uint32_t sx = 0; sx < v.w; ++sx) {
                uint32_t g = v.mono ? ((src[sx >> 3] >> (7 - (sx & 7))) & 1) * 255u : src[sx];
                const uint32_t px = 0xff000000u | g << 16 | g << 8 | g;
                for (uint32_t k = 0; k < scale; ++k) line[size_t(sx) * scale + k] = px;
            }
            for (uint32_t k = 0; k < scale; ++k) {
                volatile uint32_t *dst = fb + uint64_t(oy + sy * scale + k) * pitch + ox;
                // Device memory: plain aligned 32-bit stores only. memcpy may issue unaligned
                // vector stores, which fault (SIGBUS) on a BAR mapping.
                for (size_t x = 0; x < line.size(); ++x) dst[x] = line[x];
            }
            memcpy(prev.data() + size_t(sy) * rowBytes, src, rowBytes);
            ++rowsWritten;
        }
        flush_hdp(d);
        const uint64_t t = now_ns();
        if (t < due + period) usleep(useconds_t((due + period - t) / 1000));
        if (frames % 300 == 0) {
            printf("\r  frame %llu, %llu dropped", (unsigned long long)frames, (unsigned long long)dropped);
            fflush(stdout);
        }
    }
    const double secs = double(now_ns() - start) / 1e9;
    printf("\nPlayed %llu frames in %.1f s (%llu dropped, %.1f rows rewritten per frame)\n", (unsigned long long)frames,
           secs, (unsigned long long)dropped, frames ? double(rowsWritten) / double(frames - dropped ? frames - dropped : 1) : 0.0);
    if (f != stdin) fclose(f);
    fill_black(d, fb, W, H, pitch);
    if (g_stop) {
        printf("Stopped; screen cleared to black\n");
        return 130; // like a shell after Ctrl-C, so loops around play end too
    }
    return 0;
}

// Engine and memory clocks through the VBIOS's own command tables, as
// radeon_atom_set_engine_clock / radeon_atom_set_memory_clock (and ASIC_Init
// itself) do. This is not power management: the voltage stays at the boot
// level and nothing lowers the clocks again; the SMC's dynamic power
// management (smu7_hwmgr) is not set up.
constexpr int kSetEngineClock = 10, kSetMemoryClock = 11, kGetMemoryClock = 47, kGetEngineClock = 48;

void show_clocks(atom::Context *ctx, const pectin::amdgpu::Bus &bus, const char *when) {
    Args e, m;
    const int re = atom::execute_table(ctx, kGetEngineClock, e.ps, 16);
    const int rm = atom::execute_table(ctx, kGetMemoryClock, m.ps, 16);
    printf("%s: VBIOS reports engine %s%u MHz, memory %s%u MHz\n", when, re ? "(failed) " : "",
           (e.ps[0] & 0xffffff) / 100, rm ? "(failed) " : "", (m.ps[0] & 0xffffff) / 100);
    pectin::amdgpu::print_thermal(bus);
}

constexpr int kMaxTempForRaise = 80; // C; Polaris throttles near 90 and shuts down near 104

int set_clocks(atom::Context *ctx, const pectin::amdgpu::Bus &bus, uint32_t sclkMHz, uint32_t mclkMHz, int fanPct) {
    uint32_t ds = 0, dm = 0;
    atom::default_clocks(ctx, &ds, &dm);
    printf("VBIOS defaults (FirmwareInfo): engine %u MHz, memory %u MHz\n", ds / 100, dm / 100);
    show_clocks(ctx, bus, "Before");
    int r = 0;
    if (fanPct >= 0) r |= pectin::amdgpu::set_fan_percent(bus, uint32_t(fanPct));
    if ((sclkMHz || mclkMHz) && pectin::amdgpu::dpm_running(bus)) {
        printf("Not changing clocks: power management is running and picks the clocks itself\n");
        printf("\n===== Results =====\nRESULT: refused, DPM is on\n");
        return 1;
    }
    const int temp = pectin::amdgpu::gpu_temperature(bus);
    if ((sclkMHz || mclkMHz) && (temp < 0 || temp >= kMaxTempForRaise)) {
        printf("Not changing clocks: GPU temperature %d C (need a valid reading below %d C)\n", temp, kMaxTempForRaise);
        printf("\n===== Results =====\nRESULT: refused, too hot or no temperature reading\n");
        return 1;
    }
    if (sclkMHz) {
        Args a;
        a.ps[0] = sclkMHz * 100; /* 10 kHz units; flags in the top byte stay 0 */
        printf("SetEngineClock %u MHz\n", sclkMHz);
        r |= run(ctx, kSetEngineClock, a);
    }
    if (mclkMHz) {
        Args a;
        a.ps[0] = mclkMHz * 100;
        printf("SetMemoryClock %u MHz\n", mclkMHz);
        r |= run(ctx, kSetMemoryClock, a);
    }
    if (sclkMHz || mclkMHz || fanPct >= 0) show_clocks(ctx, bus, "After");
    printf("\n===== Results =====\nRESULT: %s\n", r ? "a clock table failed" : "done");
    return r ? 1 : 0;
}

// Bridges for pm/pectin_pm.c (Linux SMU7 powerplay): register access and the
// AtomBIOS interpreter, as amdgpu's CGS and atom.c give them to powerplay.
int pm_atom_exec(void *a, int index, uint32_t *p, int n) {
    return atom::execute_table(static_cast<atom::Context *>(a), index, p, n);
}
int pm_atom_data(void *a, int index, uint16_t *o, uint16_t *sz, uint8_t *f, uint8_t *c) {
    return atom::data_table(static_cast<atom::Context *>(a), index, o, sz, f, c) ? 1 : 0;
}
int pm_atom_cmd(void *a, int index, uint8_t *f, uint8_t *c) {
    return atom::command_revision(static_cast<atom::Context *>(a), index, f, c) ? 1 : 0;
}

void usage() {
    fprintf(stderr,
            "usage: sudo pectin-amdgpu [options] info|modeset|pattern|off\n"
            "       sudo pectin-amdgpu play FILE|- [--size WxH] [--fps N] [--gray]\n"
            "       sudo pectin-amdgpu desktop [--fps N] [--left] [--seconds S] [--cpu-copy] [--capture-main | --scanout [--full-frames]]\n"
            "       sudo pectin-amdgpu snapshot FILE.ppm   (what CRTC 0 shows)\n"
            "                                         (macOS: extend the desktop onto the card; frames go by GPU DMA\n"
            "                                          after gfx-init, else or with --cpu-copy by CPU stores)\n"
            "       sudo pectin-amdgpu gfx-status | gfx-test [--fw DIR] [--chip NAME]\n"
            "       sudo pectin-amdgpu run-kernel FILE.paco [--check fill-buffer] [--fw DIR] [--chip NAME]\n"
            "       sudo pectin-amdgpu gfx-init [--fw DIR] [--chip NAME] [--no-pm] [--power-limit W] [--sclk-max MHZ] [--mclk-high]\n"
            "                                         [--pcie-gen N | --no-pcie-retrain]  (default: the fastest PCIe speed)\n"
            "                                         (start the GPU with power management, give the ring to the kernel)\n"
            "       pectin-amdgpu client-run FILE.paco [--check fill-buffer]   (no sudo; after gfx-init)\n"
            "       pectin-amdgpu host-test [STEPS]   (no sudo; GPU access to host memory, step by step)\n"
            "       sudo pectin-amdgpu clocks [--sclk MHZ] [--mclk MHZ] [--fan PCT]   (show clocks/temp/fan, or set)\n"
            "       sudo pectin-amdgpu pcie [--gen N]   (the card's side of the PCIe link; --gen: retrain at Gen N)\n"
            "       pectin-amdgpu --rom FILE info\n"
            "options:\n"
            "  --connector N   connector index from 'info' (default: first with a monitor, else 0)\n"
            "  --mode M        edid (default), 1080p, 720p or 1024x768\n"
            "  --hdmi          HDMI encoder mode instead of DVI (no audio either way)\n"
            "  --rom FILE      parse a VBIOS dump instead of the attached card (info only)\n"
            "  -v              trace every AtomBIOS command table\n"
            "  --fw DIR        linux-firmware amdgpu files for gfx-test (default ./firmware)\n"
            "  --chip NAME     firmware name prefix (default from the PCI ID: polaris10 or polaris11)\n"
            "  --direct        gfx-test: write microcode through the CP ports instead of the SMU\n"
            "  --check NAME    run-kernel: which kernel's results to check (default fill-buffer)\n"
            "play (after modeset) shows raw frames, 1 bit per pixel MSB first by default:\n"
            "  ffmpeg -i in.mp4 -vf scale=480:360 -pix_fmt monob -f rawvideo out.raw\n"
            "  --size WxH      frame size (default 480x360)\n"
            "  --fps N         frame rate (default 30)\n"
            "  --gray          8-bit grayscale frames (-pix_fmt gray) instead of 1 bit\n");
    exit(2);
}

// The card's side of the PCIe link, through the BIF's indirect port
// registers (vi.c vi_pcie_rreg: mmPCIE_INDEX 0xe, mmPCIE_DATA 0xf; bif_5_0
// ixPCIE_LC_LINK_WIDTH_CNTL 0x100100a2, ixPCIE_LC_SPEED_CNTL 0x100100a4,
// fields from bif_5_0_sh_mask.h).
//
// Found Dec 19 on the RX 580 behind the DEG-I dock: the link had trained at
// Gen 3 (the root port says so), but the card's LC_TARGET_LINK_SPEED_OVERRIDE
// held it at Gen 1 (PCIE_LC_SPEED_CNTL 0x047d0d27) and DMA to Pi RAM ran at
// ~160 MB/s. amdgpu raises the link through PCIe DPM, which gfx-init leaves
// off (the SMC must not retrain the link on its own), so gfx-init retrains it
// once here: Gen 2 then 256/332 MB/s, Gen 3 491/569 MB/s (host->VRAM/back).
constexpr uint32_t kPcieLcSpeed = 0x100100a4, kPcieLcWidth = 0x100100a2;
uint32_t pcie_port(const Device &dev, uint32_t reg) {
    dev.wr(0xe, reg);
    (void)dev.rd(0xe);
    return dev.rd(0xf);
}
void pcie_port_wr(const Device &dev, uint32_t reg, uint32_t v) {
    dev.wr(0xe, reg);
    (void)dev.rd(0xe);
    dev.wr(0xf, v);
    (void)dev.rd(0xf);
}
uint32_t pcie_show(const Device &dev, const char *when) {
    const uint32_t width = pcie_port(dev, kPcieLcWidth), speed = pcie_port(dev, kPcieLcSpeed);
    static const char *const kWidthName[8] = {"x0", "x1", "x2", "x4", "x8", "x12", "x16", "?"};
    printf("PCIe %s: PCIE_LC_SPEED_CNTL 0x%08x: current Gen%u, override %s Gen%u, other side supports Gen2 %u Gen3 %u, "
           "last change failed %u; width %s\n",
           when, speed, ((speed >> 13) & 3u) + 1u, speed & 0x4u ? "on" : "off", ((speed >> 3) & 3u) + 1u,
           (speed >> 19) & 1u, (speed >> 21) & 1u, (speed >> 12) & 1u, kWidthName[(width >> 4) & 7u]);
    return speed;
}
// Retrains at Gen 'gen' (1-3; 0: the fastest the other side supports):
// target speed override, software speed change allowed, then
// LC_INITIATE_LINK_SPEED_CHANGE, which the hardware clears when done. A link
// that can't hold the speed falls back (LC_SPEED_CHANGE_ATTEMPT_FAILED).
void pcie_retrain(const Device &dev, int gen) {
    uint32_t speed = pcie_port(dev, kPcieLcSpeed);
    if (!gen) gen = speed & 0x200000u ? 3 : speed & 0x80000u ? 2 : 1;
    if ((int)((speed >> 13) & 3u) + 1 == gen) {
        printf("PCIe link already at Gen%d\n", gen);
        return;
    }
    speed = (speed & ~(0x18u | 0x40u | 0x200u | 0x1000u)) | 0x4u | 0x20u | uint32_t(gen - 1) << 3;
    pcie_port_wr(dev, kPcieLcSpeed, speed);
    pcie_port_wr(dev, kPcieLcSpeed, speed | 0x200u);
    int ms = 0;
    for (; ms < 1000 && (pcie_port(dev, kPcieLcSpeed) & 0x200u); ++ms) usleep(1000);
    printf("PCIe speed change to Gen%d %s after %d ms\n", gen, ms < 1000 ? "finished" : "still pending", ms);
    pcie_show(dev, "after");
}

// Memory bus width in bits as gmc_v8_0_mc_init falls back to it: channels
// (MC_SHARED_CHMAP.NOOFCHAN) times 32 or 64 bits (MC_ARB_RAMCFG.CHANSIZE).
// RX 460: 4 x 32 = 128; RX 580: 8 x 32 = 256.
uint32_t vram_width(const Device &dev) {
    static const uint8_t kChannels[16] = {1, 2, 4, 8, 3, 6, 10, 12, 16, 1, 1, 1, 1, 1, 1, 1};
    const uint32_t chansize = dev.rd(0x9d8 /* mmMC_ARB_RAMCFG */) & 0x100 ? 64 : 32;
    const uint32_t numchan = kChannels[(dev.rd(0x801 /* mmMC_SHARED_CHMAP */) >> 12) & 0xf];
    return numchan * chansize;
}

} // namespace

int main(int argc, char **argv) {
    const char *romPath = nullptr, *modeName = "edid", *command = nullptr;
    const char *fwDir = "firmware", *chip = nullptr, *check = "fill-buffer";
    bool directLoad = false;
    int connectorIndex = -1;
    bool hdmi = false, left = false, cpuCopy = false, captureMain = false, scanout = false, fullFrames = false;
    uint32_t sclkMHz = 0, mclkMHz = 0;
    int pcieGen = 0;
    int fanPct = -1;
    bool noPm = false, mclkHigh = false;
    uint32_t powerLimitW = 0, sclkMaxMHz = 0;
    Video video;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--rom" && i + 1 < argc) romPath = argv[++i];
        else if (a == "--connector" && i + 1 < argc) connectorIndex = atoi(argv[++i]);
        else if (a == "--mode" && i + 1 < argc) modeName = argv[++i];
        else if (a == "--hdmi") hdmi = true;
        else if (a == "--fw" && i + 1 < argc) fwDir = argv[++i];
        else if (a == "--chip" && i + 1 < argc) chip = argv[++i];
        else if (a == "--direct") directLoad = true;
        else if (a == "--check" && i + 1 < argc) check = argv[++i];
        else if (a == "--left") left = true;
        else if (a == "--gen" && i + 1 < argc) pcieGen = atoi(argv[++i]);
        else if (a == "--pcie-gen" && i + 1 < argc) pcieGen = atoi(argv[++i]);
        else if (a == "--no-pcie-retrain") pcieGen = -1;
        else if (a == "--sclk" && i + 1 < argc) sclkMHz = uint32_t(strtoul(argv[++i], nullptr, 10));
        else if (a == "--mclk" && i + 1 < argc) mclkMHz = uint32_t(strtoul(argv[++i], nullptr, 10));
        else if (a == "--no-pm") noPm = true;
        else if (a == "--mclk-high") mclkHigh = true;
        else if (a == "--power-limit" && i + 1 < argc) powerLimitW = uint32_t(strtoul(argv[++i], nullptr, 10));
        else if (a == "--sclk-max" && i + 1 < argc) sclkMaxMHz = uint32_t(strtoul(argv[++i], nullptr, 10));
        else if (a == "--fan" && i + 1 < argc) fanPct = int(strtol(argv[++i], nullptr, 10));
        else if (a == "-v") verbose = g_atom_trace = true;
        else if (a == "--size" && i + 1 < argc) {
            if (sscanf(argv[++i], "%ux%u", &video.w, &video.h) != 2 || !video.w || !video.h) usage();
        } else if (a == "--fps" && i + 1 < argc) {
            video.fps = atof(argv[++i]);
            if (!(video.fps > 0)) usage();
        } else if (a == "--gray") video.mono = false;
        else if (a == "--seconds" && i + 1 < argc) video.seconds = atof(argv[++i]);
        else if (a == "--cpu-copy") cpuCopy = true;
        else if (a == "--capture-main") captureMain = true;
        else if (a == "--scanout") scanout = true;
        else if (a == "--full-frames") fullFrames = true;
        else if ((a[0] != '-' || a == "-") && command && !video.path) video.path = argv[i];
        else if (a[0] != '-' && !command) command = argv[i];
        else usage();
    }
    if (!command) usage();
    const std::string cmd = command;
    if (cmd != "info" && cmd != "modeset" && cmd != "pattern" && cmd != "off" && cmd != "play" &&
        cmd != "desktop" && cmd != "gfx-status" && cmd != "gfx-test" && cmd != "run-kernel" && cmd != "gfx-init" &&
        cmd != "client-run" && cmd != "clocks" && cmd != "host-test" && cmd != "pcie" && cmd != "snapshot")
        usage();
    if (cmd == "host-test") return host_test(video.path ? atoi(video.path) : 99);
    if ((cmd == "play" || cmd == "run-kernel" || cmd == "client-run" || cmd == "snapshot") != (video.path != nullptr)) usage();
    if (cmd == "client-run") return client_run_kernel(video.path, check);

    Device dev;
    if (romPath) {
        if (cmd != "info") die("--rom only supports 'info'");
        load_rom(dev, romPath);
    } else {
        open_hardware(dev);
    }
    atom::Card card{&dev, card_rd, card_wr};
    atom::Context *ctx = atom::parse(card, dev.rom.data(), uint32_t(dev.rom.size()));
    if (!ctx) die("the VBIOS is not a usable AtomBIOS image");

    if (!dev.offline) {
        const uint32_t memsize = dev.rd(mmCONFIG_MEMSIZE);
        printf("CONFIG_MEMSIZE %u MiB, FB at MC 0x%llx\n", memsize, (unsigned long long)fb_base(dev));
        if (!memsize || memsize == 0xffffffffu) die("the GPU is not posted; boot a kernel with AtomBIOS post support");
    }

    if (cmd == "pcie") {
        printf("\n===== Results =====\n");
        pcie_show(dev, "before");
        if (pcieGen >= 1 && pcieGen <= 3) pcie_retrain(dev, pcieGen);
        atom::destroy(ctx);
        return 0;
    }
    if (!chip) chip = pectin::amdgpu::firmware_chip(dev.deviceId);
    if (cmd == "gfx-init") {
        pectin::amdgpu::Bus bus{&dev, card_rd, card_wr, dev.vram, dev.vramSize, dev.deviceId, dev.revision};
        pectin_pm_host pm{};
        pm.cookie = &dev;
        pm.rd = card_rd;
        pm.wr = card_wr;
        pm.atom = ctx;
        pm.atom_exec = pm_atom_exec;
        pm.atom_data = pm_atom_data;
        pm.atom_cmd_rev = pm_atom_cmd;
        pm.bios = dev.rom.data();
        pm.device = dev.deviceId;
        pm.revision = dev.revision;
        pm.subsystem_vendor = dev.subsystemVendor;
        pm.subsystem_device = dev.subsystemId;
        pm.vram_width = vram_width(dev);
        pm.power_limit_w = powerLimitW;
        pm.sclk_max_mhz = sclkMaxMHz;
        pm.mclk_high = mclkHigh;
        if (!noPm && !directLoad) bus.pm = &pm;
        pectin::amdgpu::Handoff h{};
        const int r = pectin::amdgpu::gfx_init(bus, fwDir, chip, directLoad, h);
        atom::destroy(ctx);
        if (r) return r;
        hand_off(h);
        if (pcieGen >= 0) pcie_retrain(dev, pcieGen);
        printf("\n===== Results =====\nRESULT: the GPU is running and the kernel owns its ring. Without sudo, run:\n"
               "  ./pectin-amdgpu client-run fill.paco\n");
        return 0;
    }
    if (cmd == "clocks") {
        const pectin::amdgpu::Bus bus{&dev, card_rd, card_wr, dev.vram, dev.vramSize, dev.deviceId, dev.revision};
        const int r = set_clocks(ctx, bus, sclkMHz, mclkMHz, fanPct);
        atom::destroy(ctx);
        return r;
    }
    if (cmd == "gfx-status" || cmd == "gfx-test" || cmd == "run-kernel") {
        const pectin::amdgpu::Bus bus{&dev, card_rd, card_wr, dev.vram, dev.vramSize, dev.deviceId, dev.revision};
        int r = 0;
        if (cmd == "gfx-status") pectin::amdgpu::gfx_status(bus);
        else if (cmd == "gfx-test") r = pectin::amdgpu::gfx_ring_test(bus, fwDir, chip, directLoad);
        else r = pectin::amdgpu::gfx_run_kernel(bus, fwDir, chip, directLoad, video.path, check);
        atom::destroy(ctx);
        return r;
    }
    if (cmd == "desktop") {
#ifdef __APPLE__
        const Scanout so = current_scanout(dev);
        pectin_desktop::Target target{so.fb, so.W, so.H, so.pitch,
                                      [](void *c) { flush_hdp(*static_cast<const Device *>(c)); }, &dev};
        const uint64_t scanMc = uint64_t(dev.rd(mmGRPH_PRIMARY_SURFACE_ADDRESS_HIGH)) << 32 |
                                dev.rd(mmGRPH_PRIMARY_SURFACE_ADDRESS);
        if (scanout) {
            const bool ok = dmadesk::open(scanMc, so.W, so.H, so.pitch);
            const int r = ok ? dmadesk::scanout_mirror(dev, video.fps, video.seconds, !fullFrames) : 1;
            atom::destroy(ctx);
            return r;
        }
        if (!cpuCopy && dmadesk::open(scanMc, so.W, so.H, so.pitch)) {
            target.copy_rects = dmadesk::copy_rects;
            target.gpu_stats = dmadesk::stats;
        }
        target.seconds = video.seconds;
        target.capture_main = captureMain;
        const int r = pectin_desktop::run(target, video.fps, left);
        atom::destroy(ctx);
        return r;
#else
        (void)left;
        die("desktop needs macOS");
#endif
    }
    if (cmd == "snapshot") { // what CRTC 0 shows, as a binary PPM (read through the VRAM BAR)
        const Scanout so = current_scanout(dev);
        FILE *f = fopen(video.path, "wb");
        if (!f) die("cannot write %s: %s", video.path, strerror(errno));
        fprintf(f, "P6\n%u %u\n255\n", so.W, so.H);
        std::vector<uint8_t> row(size_t(so.W) * 3);
        // the hardware cursor too, blended as the display does (premultiplied alpha)
        const bool cur = dev.rd(mmCUR_CONTROL) & 1;
        const uint32_t cpos = dev.rd(mmCUR_POSITION), csz = dev.rd(mmCUR_SIZE), chot = dev.rd(mmCUR_HOT_SPOT);
        const int32_t cx = int32_t(cpos >> 16 & 0x3fff) - int32_t(chot >> 16 & 0x7f),
                      cy = int32_t(cpos & 0x3fff) - int32_t(chot & 0x7f);
        const int32_t cw = int32_t(csz >> 16 & 0x7f) + 1, chh = int32_t(csz & 0x7f) + 1;
        const uint64_t cmc = uint64_t(dev.rd(mmCUR_SURFACE_ADDRESS_HIGH)) << 32 | dev.rd(mmCUR_SURFACE_ADDRESS);
        const bool curOk = cur && cmc >= fb_base(dev) && cmc - fb_base(dev) + 128 * 128 * 4 <= dev.vramSize;
        const volatile uint32_t *cimg =
            curOk ? reinterpret_cast<const volatile uint32_t *>(dev.vram + (cmc - fb_base(dev))) : nullptr;
        if (cur) printf("hardware cursor %dx%d at %d,%d%s\n", cw, chh, cx, cy, curOk ? "" : " (image outside the BAR)");
        for (uint32_t y = 0; y < so.H; ++y) {
            for (uint32_t x = 0; x < so.W; ++x) {
                uint32_t p = so.fb[size_t(y) * so.pitch + x];
                const int32_t ux = int32_t(x) - cx, uy = int32_t(y) - cy;
                if (cimg && ux >= 0 && uy >= 0 && ux < cw && uy < chh) {
                    const uint32_t c = cimg[uy * 128 + ux], a = c >> 24;
                    uint32_t o = 0;
                    for (int k = 0; k < 24; k += 8)
                        o |= std::min<uint32_t>(255, (c >> k & 255) + (p >> k & 255) * (255 - a) / 255) << k;
                    p = o;
                }
                row[x * 3] = uint8_t(p >> 16), row[x * 3 + 1] = uint8_t(p >> 8), row[x * 3 + 2] = uint8_t(p);
            }
            fwrite(row.data(), 1, row.size(), f);
        }
        fclose(f);
        printf("wrote %ux%u snapshot of CRTC 0 to %s\n", so.W, so.H, video.path);
        atom::destroy(ctx);
        return 0;
    }
    if (cmd == "play") {
        const int r = play(dev, video);
        atom::destroy(ctx);
        return r;
    }

    const auto cons = connectors(dev, ctx);
    std::vector<bool> monitor(cons.size());
    std::vector<Mode> preferred(cons.size());
    std::vector<bool> hasPreferred(cons.size());

    if (cmd == "info") {
        static const int tables[] = {kSetPixelClock, kSetDCEClock, kDIGxEncoderControl, kDIG1TransmitterControl,
                                     kSelectCRTC_Source, kSetCRTC_UsingDTDTiming, kEnableCRTC, kBlankCRTC,
                                     kEnableDispPowerGating, kUpdateCRTC_DoubleBufferRegisters,
                                     kProcessI2cChannelTransaction};
        printf("Command tables:");
        for (int t : tables) {
            uint8_t f = 0, c = 0;
            if (atom::command_revision(ctx, t, &f, &c)) printf(" %s %u.%u,", command_name(t), f, c);
            else printf(" %s absent,", command_name(t));
        }
        printf("\n");
    }
    for (size_t i = 0; i < cons.size(); ++i) {
        const auto &c = cons[i];
        uint8_t edid[128];
        if (!dev.offline && read_edid(ctx, c, edid)) {
            monitor[i] = true;
            hasPreferred[i] = edid_preferred(edid, preferred[i]);
        }
        if (cmd == "info") {
            printf("Connector %zu: %s (object 0x%04x), encoder 0x%02x link %c, DDC line 0x%02x, HPD %d%s\n", i,
                   connector_name(c.id()), c.objectId, c.encoderId(), c.linkb() ? 'B' : 'A', c.i2cLine, c.hpd + 1,
                   dev.offline ? "" : monitor[i] ? ", monitor present" : ", no monitor answered on DDC");
            if (monitor[i]) print_edid(edid);
            if (!dev.offline && c.hpd >= 0) {
                // HPD sense needs the pin's block enabled; a sink that drives HPD high is plugged in.
                dev.mask(mmDC_HPD_CONTROL + kHpdOffset[c.hpd], 0, 0x10000000);
                usleep(20000);
                printf("  HPD pin %s\n", dev.rd(mmDC_HPD_INT_STATUS + kHpdOffset[c.hpd]) & 2u ? "HIGH (sink connected)" : "low");
            }
        }
    }
    if (cmd == "info") {
        if (!dev.offline)
            for (uint8_t crtc = 0; crtc < 6; ++crtc) report_crtc(dev, crtc);
        atom::destroy(ctx);
        return 0;
    }

    if (cons.empty()) die("no connectors found in the VBIOS object table");
    if (connectorIndex < 0) {
        connectorIndex = 0;
        for (size_t i = 0; i < cons.size(); ++i)
            if (monitor[i] && !is_dp(cons[i].id())) {
                connectorIndex = int(i);
                break;
            }
    }
    if (connectorIndex >= int(cons.size())) die("no connector %d", connectorIndex);
    Plan p;
    p.con = cons[size_t(connectorIndex)];
    if (is_dp(p.con.id())) die("connector %d is DisplayPort; this tool only drives TMDS (DVI/HDMI) so far", connectorIndex);
    p.encoderMode = hdmi && is_hdmi(p.con.id()) ? ATOM_ENCODER_MODE_HDMI : ATOM_ENCODER_MODE_DVI;
    const std::string m = modeName;
    if (m == "1080p") p.mode = k1080p;
    else if (m == "720p") p.mode = k720p;
    else if (m == "1024x768") p.mode = k1024x768;
    else if (m == "edid") {
        p.mode = k1080p;
        if (hasPreferred[size_t(connectorIndex)] && preferred[size_t(connectorIndex)].clock <= 165000)
            p.mode = preferred[size_t(connectorIndex)];
        else if (hasPreferred[size_t(connectorIndex)])
            printf("EDID prefers a mode above 165 MHz; using 1080p60 instead\n");
    } else usage();

    int r = 0;
    if (cmd == "modeset") r = modeset(dev, ctx, p);
    else if (cmd == "pattern") draw_pattern(dev, p);
    else if (cmd == "off") r = disable(dev, ctx, p);
    atom::destroy(ctx);
    return r;
}
