/* Native AppleSMC (`PectinPi5SMC` / `PectinPi5SMCClient`) + Apple Silicon `IOHIDEventService`
 * thermal sensors (`PectinPi5ThermalSensor`) for Raspberry Pi 5 / Compute Module 5.
 *
 * Several compatibility keys share one source:
 *   - Tp01, Tp05, TC0P, TC0D and Tg0f share the SoC temperature (mailbox / fan poll cache).
 *   - NVMe SSD temperature: NVMe Admin Get Log Page SMART/Health (when PCIe1 NVMe is online)
 *   - VDD_CORE supplies voltage and current. Rail power is exposed by name in Pi5PowerRails.
 *   - F0Ac reports measured RPM. F0Tg represents an explicit client request.
 *
 * Compiled with `-mgeneral-regs-only`: IEEE-754 binary32 (`'flt '`) conversion uses pure 64-bit
 * integer arithmetic with zero FP/NEON instructions. All runtime metadata lives on the heap
 * (`kpi_IOMallocData`) to preserve `KEXT_RW_MAX` headroom.
 */

#include "smc_pi5.hpp"
#include "smc_keys.hpp"

#include <stddef.h>
#include <stdint.h>

#include "fan_rp1.hpp"
#include "nvme_bcm2712.hpp"
#include "pwrbtn_kpi_slots.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"

namespace pectin::smc {
namespace {

struct IOWorkLoop;
struct IOHIDEvent;

extern "C" {
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
extern const uint64_t kpi_pwrbtn_vtable_IOHIDEventService[];
extern const OSMetaClass kpi_pwrbtn_gMetaClass_IOHIDEventService;
void kpi_pwrbtn_IOHIDEventService_ctor(void *self, const OSMetaClass *meta);
bool kpi_pwrbtn_IOHIDEventService_init(void *self, OSDictionary *props);
bool kpi_pwrbtn_IOHIDEventService_start(void *self, IOService *provider);
bool kpi_pwrbtn_IOHIDEventService_handleStart(void *self, IOService *provider);
IOHIDEvent *kpi_pwrbtn_IOHIDEvent_temperatureEvent(uint64_t timestamp, int32_t level_q16_16,
                                                   uint32_t options);
IOWorkLoop *kpi_pwrbtn_IOWorkLoop_workLoop();
uint64_t kpi_mach_absolute_time();
}

/* =========================================================================
 * Verified macOS 27.2.1 AppleSMC 80-byte ABI (selector 2 = KERNEL_INDEX_SMC)
 * ========================================================================= */
inline constexpr uint32_t kSmcSelOpen  = 0u;
inline constexpr uint32_t kSmcSelClose = 1u;
inline constexpr uint32_t kSmcSelYpc   = 2u;

inline constexpr uint8_t kSmcCmdReadKey         = 5u;
inline constexpr uint8_t kSmcCmdWriteKey        = 6u;
inline constexpr uint8_t kSmcCmdGetKeyFromIndex = 8u;
inline constexpr uint8_t kSmcCmdGetKeyInfo      = 9u;

inline constexpr uint8_t kSmcResultSuccess     = 0x00u;
inline constexpr uint8_t kSmcResultKeyNotFound = 0x84u;
inline constexpr uint8_t kSmcResultNotWritable = 0x86u;
/* GetKeyFromIndex past the last key. libSMC's SMCGetKeyFromIndex() reports the end of the list for this value only. */
inline constexpr uint8_t kSmcResultIndexPastEnd = 0xb8u;
struct SmcKeyDataVers {
    uint8_t major;
    uint8_t minor;
    uint8_t build;
    uint8_t reserved;
    uint16_t release;
};

struct SmcKeyDataPLimit {
    uint16_t version;
    uint16_t length;
    uint32_t cpu_plimit;
    uint32_t gpu_plimit;
    uint32_t mem_plimit;
};

struct SmcKeyDataKeyInfo {
    uint32_t data_size;
    uint32_t data_type;
    uint8_t data_attributes;
    uint8_t _pad[3];
};

struct SmcKeyData {
    uint32_t key;                /* +0x00 */
    SmcKeyDataVers vers;         /* +0x04 (6B + 2B pad) */
    uint8_t _pad0[2];            /* +0x0A */
    SmcKeyDataPLimit plimit;     /* +0x0C (16B) */
    SmcKeyDataKeyInfo key_info;  /* +0x1C (12B) */
    uint8_t result;              /* +0x28 */
    uint8_t status;              /* +0x29 */
    uint8_t data8;               /* +0x2A */
    uint8_t _pad1;               /* +0x2B */
    uint32_t data32;             /* +0x2C */
    uint8_t bytes[32];           /* +0x30 */
};

static_assert(sizeof(SmcKeyData) == 80u);
static_assert(offsetof(SmcKeyData, key_info) == 28u);
static_assert(offsetof(SmcKeyData, result) == 40u);
static_assert(offsetof(SmcKeyData, data8) == 42u);
static_assert(offsetof(SmcKeyData, data32) == 44u);
static_assert(offsetof(SmcKeyData, bytes) == 48u);

/* Pure-integer IEEE-754 binary32 conversion (zero FP/NEON instructions for -mgeneral-regs-only). */
uint32_t u64_ratio_to_f32_bits(uint64_t num, uint64_t den) noexcept {
    if (num == 0ULL || den == 0ULL) return 0u;
    int exp = 0;
    while (((num | den) >> 38) != 0ULL) {
        num >>= 1;
        den >>= 1;
        if (den == 0ULL) return 0u;
    }
    while (num < den) {
        num <<= 1;
        --exp;
    }
    while (num >= (den << 1)) {
        den <<= 1;
        ++exp;
    }
    uint32_t sig = 0u;
    for (int bit = 23; bit >= 0; --bit) {
        if (num >= den) {
            sig |= (1u << bit);
            num -= den;
        }
        num <<= 1;
    }
    if (num >= den) {
        ++sig;
        if (sig == (1u << 24)) {
            sig >>= 1;
            ++exp;
        }
    }
    const int biased = exp + 127;
    if (biased <= 0) return 0u;
    if (biased >= 255) return 0x7F800000u;
    return (static_cast<uint32_t>(biased) << 23) | (sig & 0x7FFFFFu);
}

void put_le32(uint8_t *dst, uint32_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

void put_be32(uint8_t *dst, uint32_t v) noexcept {
    dst[0] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[3] = static_cast<uint8_t>(v & 0xFFu);
}

void put_sp78_from_millic(uint8_t *dst, uint32_t mc) noexcept {
    const uint32_t q8 = (mc * 256u + 500u) / 1000u;
    const uint16_t v = (q8 > 0x7FFFu) ? 0x7FFFu : static_cast<uint16_t>(q8);
    dst[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[1] = static_cast<uint8_t>(v & 0xFFu);
}

uint32_t read_soc_temp_millic() noexcept {
    fan::Telemetry ft{};
    fan::query_telemetry(ft);
    if (ft.temp_millic > 0u && ft.temp_millic < 125000u) return ft.temp_millic;
    uint32_t mc = 0u;
    if (mbox::get_temperature(&mc) && mc > 0u && mc < 125000u) return mc;
    return 0u;
}

void fill_key_value(const KeyDef &def, uint32_t key_count, const fan::Telemetry &ft,
                    SmcKeyData &out) noexcept {
    out.key_info.data_size = def.data_size;
    out.key_info.data_type = def.data_type;
    out.key_info.data_attributes = attributes(def.kind,ft);

    switch (def.kind) {
        case KeyKind::KeyCount:
            put_be32(out.bytes, key_count);
            break;
        case KeyKind::SocTempFlt:
            put_le32(out.bytes, u64_ratio_to_f32_bits(read_soc_temp_millic(), 1000ULL));
            break;
        case KeyKind::SocTempSp78:
            put_sp78_from_millic(out.bytes, read_soc_temp_millic());
            break;
        case KeyKind::NvmeTempFlt: {
            uint32_t mc = 0u;
            (void)nvme::read_temperature_millic(&mc);
            put_le32(out.bytes, u64_ratio_to_f32_bits(mc, 1000ULL));
            break;
        }
        case KeyKind::VddCoreVolt:
        case KeyKind::VddCoreCurr: {
            uint64_t uv, ua;
            if (!mbox::latest_pmic(&uv, &ua)) {
                out.result = kSmcResultKeyNotFound;
                break;
            }
            const auto reading = def.kind == KeyKind::VddCoreVolt ? uv : ua;
            put_le32(out.bytes, u64_ratio_to_f32_bits(reading, 1000000ULL));
            break;
        }
        case KeyKind::FanNum:
            out.bytes[0] = ft.active ? 1u : 0u;
            break;
        case KeyKind::FanActualRpm:
            put_le32(out.bytes, u64_ratio_to_f32_bits(ft.tach_rpm,1));
            break;
        case KeyKind::FanTargetRpm:
            put_le32(out.bytes, u64_ratio_to_f32_bits(ft.requested_rpm,1));
            break;
        case KeyKind::FanMode:
            out.bytes[0] = ft.manual ? 1 : 0;
            break;
        case KeyKind::HeatLevel:
            put_le32(out.bytes, mbox::heat_level());
            break;
    }
}

/* =========================================================================
 * Runtime State (heap-allocated to keep static .bss = 8 bytes)
 * ========================================================================= */
inline constexpr uint32_t kUcInstanceSize = 0x200u;
inline constexpr uint32_t kHidPageAppleVendor = 0xFF00u;
inline constexpr uint32_t kHidUsageTempSensor = 0x0005u;
inline constexpr uint32_t kHidEventTypeTemp   = 15u;
inline constexpr uint32_t kSensorSocDie       = 0u;
inline constexpr uint32_t kSensorNvme         = 1u;

using DtorFn = void (*)(void *);

struct State {
    CustomMetaClass smc_meta;
    CustomMetaClass uc_meta;
    CustomMetaClass hid_meta;
    uint64_t *smc_vptr;
    uint64_t *uc_vptr;
    uint64_t *hid_vptr;
    DtorFn uc_base_dtor;
    void *smc_svc;
    IOWorkLoop *hid_wl;
    uint32_t hid_extra_off;
    uint32_t hid_sensors_registered;
    bool started;
};

State *g = nullptr;

OSObject *no_factory(const OSMetaClass *) noexcept { return nullptr; }
void dtor_noop(void *) noexcept {}
IOReturn smc_unsupported_stub(void *) noexcept { return kIOReturnUnsupported; }

/* ---- PectinPi5SMCClient (IOUserClient) ---- */
const OSMetaClass *uc_getMetaClass(const void *) noexcept { return g->uc_meta.as_meta(); }

void uc_dtor_d1(void *self) noexcept {
    fan::release(self);
    if (g && g->uc_base_dtor) g->uc_base_dtor(self);
}

void uc_dtor_d0(void *self) noexcept {
    uc_dtor_d1(self);
    kpi_IOFreeData(self, kUcInstanceSize);
}

IOReturn uc_clientClose(void *self) noexcept {
    fan::release(self);
    kpi_IOService_terminate(static_cast<IOService *>(self), 0u);
    return kIOReturnSuccess;
}

IOReturn uc_externalMethod(void *self, uint32_t selector, IOExternalMethodArguments *args,
                           IOExternalMethodDispatch *, OSObject *, void *) noexcept {
    if (!args) return kIOReturnBadArgument;
    if (selector == kSmcSelClose) fan::release(self);
    if (selector == kSmcSelOpen || selector == kSmcSelClose) return kIOReturnSuccess;
    if (selector != kSmcSelYpc) return kIOReturnUnsupported;

    if (!args->structureInput || args->structureInputSize < sizeof(SmcKeyData) ||
        !args->structureOutput || args->structureOutputSize < sizeof(SmcKeyData)) {
        return kIOReturnBadArgument;
    }

    SmcKeyData in{};
    SmcKeyData out{};
    mem_copy(&in, args->structureInput, sizeof(in));

    fan::Telemetry ft{};
    fan::query_telemetry(ft);
    const bool has_nvme = nvme::is_online();
    const uint32_t nkeys = active_key_count(has_nvme, ft);

    switch (in.data8) {
        case kSmcCmdGetKeyFromIndex: {
            const KeyDef *def = find_key_by_index(in.data32, has_nvme, ft);
            if (!def) {
                out.result = kSmcResultIndexPastEnd;
            } else {
                out.key = def->key;
                out.result = kSmcResultSuccess;
            }
            break;
        }
        case kSmcCmdGetKeyInfo: {
            const KeyDef *def = find_key_by_code(in.key, has_nvme, ft);
            if (!def) {
                out.result = kSmcResultKeyNotFound;
            } else {
                out.key = def->key;
                out.key_info.data_size = def->data_size;
                out.key_info.data_type = def->data_type;
                out.key_info.data_attributes = attributes(def->kind,ft);
                out.result = kSmcResultSuccess;
            }
            break;
        }
        case kSmcCmdReadKey: {
            const KeyDef *def = find_key_by_code(in.key, has_nvme, ft);
            if (!def) {
                out.result = kSmcResultKeyNotFound;
            } else {
                out.key = def->key;
                out.result = kSmcResultSuccess;
                fill_key_value(*def, nkeys, ft, out);
            }
            break;
        }
        case kSmcCmdWriteKey: {
            const KeyDef *def = find_key_by_code(in.key,has_nvme,ft);
            if (!def) { out.result = kSmcResultKeyNotFound; break; }
            const bool mode = def->kind == KeyKind::FanMode;
            if (!mode && def->kind != KeyKind::FanTargetRpm) {
                out.result = kSmcResultNotWritable;
                break;
            }
            if (in.key_info.data_size != def->data_size) { out.result = 0x87; break; }
            if (in.key_info.data_type && in.key_info.data_type != def->data_type)
                return kIOReturnBadArgument;
            const auto value = mode ? in.bytes[0] : target_rpm(in.bytes);
            switch (fan::request(self,mode,value)) {
                case fan::Result::Success: out.key = in.key; break;
                case fan::Result::Denied: return kIOReturnNotPrivileged;
                case fan::Result::Busy: return kIOReturnBusy;
                case fan::Result::Invalid: return kIOReturnBadArgument;
                case fan::Result::Unavailable: return kIOReturnNotReady;
            }
            break;
        }
        default:
            out.result = kSmcResultKeyNotFound;
            break;
    }

    mem_copy(args->structureOutput, &out, sizeof(out));
    args->structureOutputSize = sizeof(out);
    return kIOReturnSuccess;
}

/* ---- PectinPi5SMC (AppleSMC subclass) ---- */
const OSMetaClass *smc_getMetaClass(const void *) noexcept { return g->smc_meta.as_meta(); }

/* Block stock AppleSMC* kernel driver personalities from attaching while allowing
 * userspace IOServiceMatching("AppleSMC") queries to match cleanly. */
bool smc_matchPropertyTableScore(void *, OSDictionary *, int32_t *) noexcept { return false; }

bool smc_matchPropertyTable(void *, OSDictionary *table) noexcept {
    if (!table) return true;
    if (kpi_OSDictionary_getObject(table, "CFBundleIdentifier") != nullptr ||
        kpi_OSDictionary_getObject(table, "IOClass") != nullptr) {
        return false;
    }
    return true;
}

IOReturn smc_newUserClient5(void *self, task_t owning_task, void *security_id, uint32_t type,
                            OSDictionary *properties, IOUserClient **handler) noexcept {
    if (!handler || !g || !g->uc_vptr) return kIOReturnBadArgument;
    void *mem = kpi_IOMallocData(kUcInstanceSize);
    if (!mem) return kIOReturnNoMemory;
    mem_zero(mem, kUcInstanceSize);

    kpi_IOUserClient_ctor(mem, g->uc_meta.as_meta());
    install_vptr(mem, g->uc_vptr);
    kpi_OSMetaClass_instanceConstructed(g->uc_meta.as_meta());

    auto *uc_svc = static_cast<IOService *>(mem);
    if (!kpi_IOUserClient_initWithTask4(mem, owning_task, security_id, type, properties) ||
        !kpi_IOService_attach(uc_svc, static_cast<IOService *>(self)) ||
        !kpi_IOService_start(uc_svc, static_cast<IOService *>(self))) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(mem));
        return kIOReturnError;
    }
    *handler = static_cast<IOUserClient *>(mem);
    return kIOReturnSuccess;
}

IOReturn smc_newUserClient4(void *self, task_t owning_task, void *security_id, uint32_t type,
                            IOUserClient **handler) noexcept {
    return smc_newUserClient5(self, owning_task, security_id, type, nullptr, handler);
}

/* AppleSMC::smcReadKeyWithSMC, which AppleSMCSensorDispatcher calls with room for eight bytes. */
uint8_t smc_readKey(void *, uint32_t key, uint8_t, uint64_t size, void *value) noexcept {
    fan::Telemetry ft{};
    fan::query_telemetry(ft);
    const bool has_nvme = nvme::is_online();
    const KeyDef *def = find_key_by_code(key, has_nvme, ft);
    if (!def || !value || size < def->data_size) return kSmcResultKeyNotFound;
    SmcKeyData out{};
    fill_key_value(*def, active_key_count(has_nvme, ft), ft, out);
    if (out.result == kSmcResultSuccess) mem_copy(value, out.bytes, def->data_size);
    return out.result;
}

bool start_smc_service(IOService *resources) noexcept {
    const int smc_krc = kpi_OSKextLoadKextWithIdentifier("com.apple.driver.AppleSMC");
    const bool has_smc_base =
        (smc_krc == 0) &&
        (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_AppleSMC) != 0ULL);
    uint32_t svc_size = 0x300u;
    if (has_smc_base) {
        const uint32_t base_sz = kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_AppleSMC);
        if (base_sz > svc_size && base_sz <= 0x2000u) svc_size = (base_sz + 15u) & ~15u;
    }

    const OSMetaClass *super_mc = has_smc_base ? &kpi_gMetaClass_AppleSMC : &kpi_gMetaClass_IOService;
    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    const bool ok_meta =
        g->uc_meta.init("PectinPi5SMCClient", &kpi_gMetaClass_IOUserClient, kUcInstanceSize, no_factory) &&
        g->smc_meta.init("PectinPi5SMC", super_mc, svc_size, no_factory);
    if (mod) kpi_OSMetaClass_postModLoad(mod);
    if (!ok_meta) {
        klog("[pectin:smc] OSMetaClass init failed\n");
        return false;
    }

    g->uc_vptr = clone_vtable(kpi_vtable_IOUserClient, kpi::kVtableSlotsIOUserClient);
    const uint32_t smc_slots = (kpi::kVtableSlotsAppleSMC > kpi::kVtableSlotsIOService)
                                   ? kpi::kVtableSlotsAppleSMC
                                   : kpi::kVtableSlotsIOService;
    auto *raw_vt = static_cast<uint64_t *>(kpi_IOMallocData((smc_slots + 2u) * sizeof(uint64_t)));
    g->smc_svc = kpi_IOMallocData(svc_size);
    if (!g->uc_vptr || !raw_vt || !g->smc_svc) return false;

    /* Copy IOService vtable and pad AppleSMC-specific slots with safe kIOReturnUnsupported stubs. */
    for (uint32_t i = 0u; i < kpi::kVtableSlotsIOService + 2u; ++i) raw_vt[i] = kpi_vtable_IOService[i];
    for (uint32_t i = kpi::kVtableSlotsIOService + 2u; i < smc_slots + 2u; ++i) {
        raw_vt[i] = reinterpret_cast<uint64_t>(smc_unsupported_stub);
    }
    g->smc_vptr = raw_vt + 2;

    g->uc_base_dtor = reinterpret_cast<DtorFn>(g->uc_vptr[kpi::kSlotDtorD1]);
    set_vslot(g->uc_vptr, kpi::kSlotDtorD1, uc_dtor_d1);
    set_vslot(g->uc_vptr, kpi::kSlotDtorD0, uc_dtor_d0);
    set_vslot(g->uc_vptr, kpi::kSlotGetMetaClass, uc_getMetaClass);
    set_vslot(g->uc_vptr, kpi::kSlotUCClientClose, uc_clientClose);
    set_vslot(g->uc_vptr, kpi::kSlotUCExternalMethod, uc_externalMethod);

    set_vslot(g->smc_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g->smc_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g->smc_vptr, kpi::kSlotGetMetaClass, smc_getMetaClass);
    set_vslot(g->smc_vptr, kpi::kSlotMatchPropertyTableScore, smc_matchPropertyTableScore);
    set_vslot(g->smc_vptr, kpi::kSlotMatchPropertyTable, smc_matchPropertyTable);
    set_vslot(g->smc_vptr, kpi::kSlotNewUserClient5, smc_newUserClient5);
    set_vslot(g->smc_vptr, kpi::kSlotNewUserClient4, smc_newUserClient4);
    set_vslot(g->smc_vptr, kpi::kSlotSmcReadKey, smc_readKey);

    mem_zero(g->smc_svc, svc_size);
    auto *svc = static_cast<IOService *>(g->smc_svc);
    kpi_IOService_ctor(svc, g->smc_meta.as_meta());
    install_vptr(svc, g->smc_vptr);
    kpi_OSMetaClass_instanceConstructed(g->smc_meta.as_meta());
    if (!kpi_IOService_init(svc, nullptr)) return false;

    kpi_IORegistryEntry_setName(svc, "AppleSMC", nullptr);
    kpi_IORegistryEntry_setPropStr(svc, "IOClass", "PectinPi5SMC");
    kpi_IORegistryEntry_setPropStr(svc, "IOUserClientClass", "PectinPi5SMCClient");
    kpi_IORegistryEntry_setPropStr(svc, "smc-version", "2.55f0");
    kpi_IORegistryEntry_setPropBool(svc, "Built-In", true);

    if (!kpi_IOService_attach(svc, resources)) return false;
    kpi_IOService_start(svc, resources);
    kpi_IOService_registerService(svc, 0u);
    // AppleSMCSensorDispatcher waits for this and accepts only a subclass of AppleSMC.
    if (has_smc_base) kpi_IOService_publishResource("AppleSMCEmbeddedResource", static_cast<OSObject *>(g->smc_svc));
    fan::Telemetry ft{};
    fan::query_telemetry(ft);
    klog("[pectin:smc] Published AppleSMC (%s, %u keys, nvme=%u fan=%u)\n",
         has_smc_base ? "AppleSMC subclass" : "IOService fallback",
         active_key_count(nvme::is_online(), ft), nvme::is_online() ? 1u : 0u,
         ft.active ? 1u : 0u);
    return true;
}

/* ---- PectinPi5ThermalSensor (IOHIDEventService subclass, 0xFF00 / 0x0005) ---- */
const OSMetaClass *hid_getMetaClass(const void *) noexcept { return g->hid_meta.as_meta(); }
IOWorkLoop *hid_getWorkLoop(const void *) noexcept { return g->hid_wl; }
uint32_t hid_getPrimaryUsagePage(void *) noexcept { return kHidPageAppleVendor; }
uint32_t hid_getPrimaryUsage(void *) noexcept { return kHidUsageTempSensor; }

bool hid_handleStart(void *self, IOService *provider) noexcept {
    return g && g->hid_wl && kpi_pwrbtn_IOHIDEventService_handleStart(self, provider);
}

IOHIDEvent *hid_copyEvent(void *self, uint32_t type, IOHIDEvent *, uint32_t) noexcept {
    if (!g || !self || type != kHidEventTypeTemp) return nullptr;
    const uint32_t sensor_id =
        *reinterpret_cast<const uint32_t *>(static_cast<const uint8_t *>(self) + g->hid_extra_off);
    uint32_t mc = 0u;
    if (sensor_id == kSensorSocDie) {
        mc = read_soc_temp_millic();
    } else if (sensor_id == kSensorNvme) {
        if (!nvme::read_temperature_millic(&mc)) return nullptr;
    } else {
        return nullptr;
    }
    if (mc == 0u || mc >= 125000u) return nullptr;
    const int32_t level_q16 = static_cast<int32_t>((static_cast<uint64_t>(mc) << 16) / 1000ULL);
    return kpi_pwrbtn_IOHIDEvent_temperatureEvent(kpi_mach_absolute_time(), level_q16, 0u);
}

bool register_hid_sensor(IOService *resources, uint32_t instance_size, uint32_t sensor_id,
                         const char *reg_name, const char *product_name, uint32_t location_id) noexcept {
    void *obj = kpi_IOMallocData(instance_size);
    if (!obj) return false;
    mem_zero(obj, instance_size);
    kpi_pwrbtn_IOHIDEventService_ctor(obj, g->hid_meta.as_meta());
    install_vptr(obj, g->hid_vptr);
    kpi_OSMetaClass_instanceConstructed(g->hid_meta.as_meta());
    *reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(obj) + g->hid_extra_off) = sensor_id;
    if (!kpi_pwrbtn_IOHIDEventService_init(obj, nullptr)) return false;

    auto *svc = static_cast<IOService *>(obj);
    kpi_IORegistryEntry_setName(svc, reg_name, nullptr);
    kpi_IORegistryEntry_setPropStr(svc, "IOClass", "PectinPi5ThermalSensor");
    kpi_IORegistryEntry_setPropStr(svc, "Product", product_name);
    kpi_IORegistryEntry_setPropStr(svc, "Manufacturer", "Raspberry Pi");
    kpi_IORegistryEntry_setPropBool(svc, "Built-In", true);
    kpi_IORegistryEntry_setPropU64(svc, "LocationID", location_id, 32u);

    if (!kpi_IOService_attach(svc, resources) || !kpi_pwrbtn_IOHIDEventService_start(svc, resources)) {
        klog("[pectin:smc] IOHIDEventService::start failed for %s\n", product_name);
        return false;
    }
    ++g->hid_sensors_registered;
    return true;
}

void start_hid_thermal_sensors(IOService *resources) noexcept {
    const int krc = kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
    const uint32_t base = kpi_OSMetaClass_getClassSize(&kpi_pwrbtn_gMetaClass_IOHIDEventService);
    if (krc != 0 || base == 0u || base > 0x400u) {
        klog("[pectin:smc] IOHIDFamily unavailable (rc=0x%x base=0x%x); skipping HID sensors\n", krc, base);
        return;
    }
    const uint32_t extra_off = (base + 15u) & ~15u;
    const uint32_t size = extra_off + 16u;
    void *mod = kpi_OSMetaClass_preModLoad("com.apple.iokit.IOHIDFamily");
    if (!mod) return;
    const bool meta_ok = g->hid_meta.init("PectinPi5ThermalSensor", &kpi_pwrbtn_gMetaClass_IOHIDEventService,
                                          size, no_factory);
    const int post_rc = kpi_OSMetaClass_postModLoad(mod);
    if (!meta_ok || post_rc != 0) return;

    g->hid_vptr = clone_vtable(kpi_pwrbtn_vtable_IOHIDEventService, kpi::kVtableSlotsIOHIDEventService);
    g->hid_wl = kpi_pwrbtn_IOWorkLoop_workLoop();
    g->hid_extra_off = extra_off;
    if (!g->hid_vptr || !g->hid_wl) return;

    set_vslot(g->hid_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g->hid_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g->hid_vptr, kpi::kSlotGetMetaClass, hid_getMetaClass);
    set_vslot(g->hid_vptr, kpi::kSlotPwrGetWorkLoop, hid_getWorkLoop);
    set_vslot(g->hid_vptr, kpi::kSlotPwrHandleStart, hid_handleStart);
    set_vslot(g->hid_vptr, kpi::kSlotPwrGetPrimaryUsagePage, hid_getPrimaryUsagePage);
    set_vslot(g->hid_vptr, kpi::kSlotPwrGetPrimaryUsage, hid_getPrimaryUsage);
    set_vslot(g->hid_vptr, kpi::kSlotPwrCopyEvent, hid_copyEvent);

    (void)register_hid_sensor(resources, size, kSensorSocDie, "PectinPi5SoCTempSensor", "PMU tdie1", 0x1001u);
    if (nvme::is_online()) {
        (void)register_hid_sensor(resources, size, kSensorNvme, "PectinPi5NVMeTempSensor", "NAND CH0 temp",
                                  0x1002u);
    }
    klog("[pectin:smc] Published %u HID thermal sensor(s) (0xFF00/0x0005)\n", g->hid_sensors_registered);
}

}  // namespace

bool start() noexcept {
    if (g && g->started) return true;
    if (!g) {
        g = static_cast<State *>(kpi_IOMallocData(sizeof(State)));
        if (!g) return false;
        mem_zero(g, sizeof(State));
    }
    IOService *resources = kpi_IOService_getResourceService();
    if (!resources) return false;

    const bool smc_ok = start_smc_service(resources);
    start_hid_thermal_sensors(resources);
    g->started = smc_ok || (g->hid_sensors_registered > 0u);
    return g->started;
}

}  // namespace pectin::smc
