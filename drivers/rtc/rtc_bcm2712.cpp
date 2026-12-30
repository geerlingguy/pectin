// IORTC adapter for the Pi 5 / CM5 DA9091 clock.
#include "pmic_clock.hpp"
#include "platform.hpp"
#include "vc_mailbox.hpp"
#include "boot_device.hpp"
#include "nvstore_ean.hpp"
#include "power_plane.hpp"

namespace pectin::rtc {
namespace {

struct Firmware {
    static bool get(uint32_t reg, uint32_t &out) noexcept { return mbox::get_rtc_reg(reg, &out); }
    static bool set(uint32_t reg, uint32_t value) noexcept { return mbox::set_rtc_reg(reg, value); }
};

constexpr char name[] = "PectinRTC";
constexpr uint32_t object_bytes = 512;
CustomMetaClass metadata{};
IOService *service{};
IOLock *write_lock{};
Clock<Firmware> clock{};
unsigned rejected{};

// timed reads the calendar as kern.monotonicclock_usecs plus the offset in
// kern.monotoniclock_offset_usecs. It takes a monotonic clock that went back,
// or a zero offset, for a reset, and a jump ahead for time that passed. Apple's
// PL031 driver counts from zero at every boot, so this clock goes on from the
// last boot by the DA9091 instead, like a Mac's clock that keeps counting across
// restarts.
Monotonic monotonic{};
bool has_monotonic{};
int64_t calendar_offset{};
bool start_unsaved{};
uint32_t power_on{}; // when macOS wants the board to start, or zero
SysctlOid seconds_oid{}, usecs_oid{}, offset_oid{};

uint64_t counter() noexcept {
    uint64_t ticks;
    __asm__ volatile("isb\nmrs %0, cntvct_el0" : "=r"(ticks));
    return ticks;
}

uint64_t monotonic_usecs() noexcept {
    uint64_t frequency;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    return monotonic.usecs(counter(), frequency);
}

void publish_time(IOService *target, Sample value) noexcept {
    if (!target || !value.readable) return;
    kpi_IORegistryEntry_setPropU64(target, "RTCEpochSeconds", value.raw, 64);
    kpi_IORegistryEntry_setPropBool(target, "RTCTimeValid", value.valid());
}

void publish_snapshot(IOService *target, const Snapshot &state) noexcept {
    const auto &battery = state.battery;
    const auto number = [target](const char *key, uint32_t value) {
        kpi_IORegistryEntry_setPropU64(target, key, value, 32);
    };
    publish_time(target, state.time);
    kpi_IORegistryEntry_setPropBool(target, "RTCBatteryPresent", is_battery_present(battery));
    if (battery.bbat_ok) {
        number("RTCBatteryMicrovolts", battery.bbat_uv);
        number("RTCBatteryMillivolts", uv_to_mv(battery.bbat_uv));
    }
    if (battery.chg_ok) {
        number("RTCChargeMicrovolts", battery.chg_uv);
        number("RTCChargeMillivolts", uv_to_mv(battery.chg_uv));
    }
    if (battery.chg_range_ok) {
        number("RTCChargeMinMicrovolts", battery.chg_min_uv);
        number("RTCChargeMaxMicrovolts", battery.chg_max_uv);
    }
    if (state.alarm_known) number("RTCAlarmEnabled", state.alarm & 1);
}

long read_seconds(void *) noexcept {
    const auto value = clock.sample();
    publish_time(service, value);
    return value.seconds();
}

void read_utc(void *self, unsigned long *seconds, unsigned int *ns) noexcept {
    const auto time = read_seconds(self);
    if (seconds) *seconds = static_cast<unsigned long>(time);
    if (ns) *ns = 0;
}

void store(uint64_t seconds, uint32_t ns, bool keep_offset = false) noexcept {
    Change result;
    uint32_t written = 0;
    {
        platform::ScopedIoLock guard(write_lock);
        if (has_monotonic && !keep_offset)
            calendar_offset = offset::from_calendar(seconds, ns, monotonic_usecs());
        result = clock.update(seconds, ns, now_usec(), written);
        if (result == Change::stored) publish_time(service, {written, true});
        if (has_monotonic && (result == Change::stored || result == Change::deferred) &&
            !clock.save_start(calendar_offset) && !start_unsaved) {
            start_unsaved = true;
            klog("[pectin:rtc] could not save the monotonic clock's start\n");
        }
        if (result == Change::invalid) {
            if (rejected >= 8) return;
            ++rejected;
        }
    }
    if (result == Change::invalid) klog("[pectin:rtc] time outside PMIC range\n");
    if (result == Change::failed) klog("[pectin:rtc] firmware write failed\n");
    if (result == Change::stored) klog("[pectin:rtc] wrote %u seconds\n", written);
}

void write_seconds(void *, long seconds) noexcept {
    // Negative signed epochs convert outside the valid firmware range.
    store(static_cast<uint64_t>(seconds), 0);
}

void write_utc(void *, unsigned long seconds, unsigned int ns) noexcept {
    store(seconds, ns);
}

// timed adjusts the offset as it learns the time, and the clock follows it.
int offset_handler(SysctlOid *oid, void *, int, SysctlReq *req) noexcept {
    int64_t value;
    {
        platform::ScopedIoLock guard(write_lock);
        value = calendar_offset;
    }
    const int error = kpi_sysctl_handle_quad(oid, &value, 0, req);
    if (error || !req->newptr) return error;
    uint64_t seconds = 0;
    uint32_t ns = 0;
    {
        platform::ScopedIoLock guard(write_lock);
        calendar_offset = value;
        if (!offset::to_calendar(value, monotonic_usecs(), seconds, ns)) return 0;
    }
    store(seconds, ns, true);
    return 0;
}

int seconds_handler(SysctlOid *oid, void *, int, SysctlReq *req) noexcept {
    uint64_t seconds = monotonic_usecs() / offset::kUsecPerSec;
    return kpi_sysctl_handle_opaque(oid, &seconds, sizeof seconds, req);
}

// A caller with room for both also gets the mach_absolute_time of the reading.
int usecs_handler(SysctlOid *oid, void *, int, SysctlReq *req) noexcept {
    uint64_t sample[2] = {monotonic_usecs(), kpi_mach_absolute_time()};
    const size_t size = req->oldlen > sizeof sample[0] ? sizeof sample : sizeof sample[0];
    return kpi_sysctl_handle_opaque(oid, sample, static_cast<int>(size), req);
}

void define(SysctlOid &oid, const char *name, int kind, SysctlHandler handler, const char *format,
            const char *description) noexcept {
    oid.parent = kpi_sysctl__kern_children;
    oid.number = kSysctlAutoNumber;
    oid.kind = kind | kSysctlKernel | kSysctlVersion2;
    oid.name = name;
    oid.handler = handler;
    oid.format = format;
    oid.description = description;
    oid.version = kSysctlOidVersion;
}

void count_from(uint32_t start, const Sample &time) noexcept {
    monotonic.start = counter();
    monotonic.base_usecs = (time.seconds() - start) * offset::kUsecPerSec;
    calendar_offset = static_cast<int64_t>(start * offset::kUsecPerSec);
    klog("[pectin:rtc] monotonic clock counts from %u\n", start);
}

// Takes the monotonic clock over from Apple's PL031 driver. Apple's virtual
// platform clock offers the offset itself, and then it stays in charge. Like
// in Apple's driver any user may write the offset: timed does not run as root.
void register_calendar() noexcept {
    uint64_t current = 0;
    size_t size = sizeof current;
    if (!kpi_kernel_sysctlbyname("kern.monotoniclock_offset_usecs", &current, &size, nullptr, 0))
        return;
    size = sizeof current;
    if (kpi_kernel_sysctlbyname("kern.monotonicclock_usecs", &current, &size, nullptr, 0)) {
        klog("[pectin:rtc] no PL031 monotonic clock, calendar offset not offered\n");
        return;
    }
    // Read again: attaching the driver took time since the first sample.
    const auto time = clock.sample();
    if (time.valid()) {
        count_from(clock.start(time), time);
    } else {
        monotonic.start = counter();
        monotonic.base_usecs = current;
    }
    has_monotonic = true;

    kpi_sysctl_unregister_oid(&kpi_pl031_sysctl_monotonicclock);
    kpi_sysctl_unregister_oid(&kpi_pl031_sysctl_monotonicclock_usecs);
    define(seconds_oid, "monotonicclock", kSysctlTypeInt | kSysctlRead, seconds_handler, "IU",
           "elapsed time");
    define(usecs_oid, "monotonicclock_usecs", kSysctlTypeQuad | kSysctlRead, usecs_handler, "Q",
           "elapsed time");
    define(offset_oid, "monotoniclock_offset_usecs",
           kSysctlTypeQuad | kSysctlRead | kSysctlWrite | kSysctlAnybody, offset_handler, "Q",
           "calendar time offset");
    kpi_sysctl_register_oid(&seconds_oid);
    kpi_sysctl_register_oid(&usecs_oid);
    kpi_sysctl_register_oid(&offset_oid);
}

// powerd passes the next start scheduled with pmset or by an app whenever it changes.
IOReturn schedule(OSObject *, const OSSymbol *, OSObject *value, uintptr_t) noexcept {
    if (!value || !kpi_OSMetaClassBase_metaCast(value, "OSData")) return kIOReturnBadArgument;
    const auto *data = reinterpret_cast<const OSData *>(value);
    PowerDate date{};
    if (kpi_OSData_getLength(data) < sizeof date) return kIOReturnBadArgument;
    mem_copy(&date, kpi_OSData_getBytesNoCopy(data), sizeof date);
    platform::ScopedIoLock guard(write_lock);
    power_on = date.epoch();
    return kIOReturnSuccess;
}

bool park(const Parked &parked) noexcept {
    return nvstore::write_note(&parked, sizeof parked);
}

// Sets the alarm only when the board turns off.
// Drives still work here: IOKit stops them after these notifications.
IOReturn power_changed(void *, void *, uint32_t type, IOService *, void *, unsigned long) noexcept {
    if (type != power::will_power_off) return kIOReturnSuccess;
    platform::ScopedIoLock guard(write_lock);
    if (!power_on) return kIOReturnSuccess;
    switch (clock.set_alarm(power_on, calendar_offset, park)) {
    case Alarm::set: klog("[pectin:rtc] the board starts at %u\n", power_on); break;
    case Alarm::past: klog("[pectin:rtc] no scheduled start: %u has passed\n", power_on); break;
    case Alarm::unsaved:
        klog("[pectin:rtc] no scheduled start: the clock's start could not be saved on the startup drive\n");
        break;
    case Alarm::failed: klog("[pectin:rtc] no scheduled start: the firmware did not set the alarm\n"); break;
    }
    return kIOReturnSuccess;
}

void register_schedule(IOService *clock_service) noexcept {
    static const OSSymbol *settings[2]{};
    static OSObject *handle{};
    auto *root = kpi_IOService_getPMRootDomain();
    settings[0] = kpi_OSSymbol_withCString("PowerByCalendarDate");
    if (!root || !settings[0] || !kpi_registerPrioritySleepWakeInterest(power_changed, clock_service, nullptr) ||
        kpi_IOPMrootDomain_registerPMSettingController(root, settings, schedule,
                                                       reinterpret_cast<OSObject *>(clock_service), 0, &handle))
        klog("[pectin:rtc] scheduled starts not offered\n");
}

// Does nothing: macOS sets no alarm time here.
void alarm(void *, IOOptionBits) noexcept {}

// Use the shared kernel interface layer for the five IORTC methods.
IOService *attach_clock(IOService *provider) noexcept {
    void *module = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    const auto ok = metadata.init(name, &kpi_gMetaClass_IORTC, object_bytes,
                                  [](const OSMetaClass *) -> OSObject * { return nullptr; });
    if (module) kpi_OSMetaClass_postModLoad(module);
    if (!ok) return nullptr;

    auto *methods = clone_vtable(kpi_vtable_IORTC, kpi::kVtableSlotsIORTC);
    if (!methods) return nullptr;
    auto no_destroy = +[](void *) noexcept {};
    set_vslot(methods, kpi::kSlotDtorD0, no_destroy);
    set_vslot(methods, kpi::kSlotDtorD1, no_destroy);
    set_vslot(methods, kpi::kSlotGetMetaClass, +[](const void *) noexcept -> const OSMetaClass * {
        return metadata.as_meta();
    });
    set_vslot(methods, kpi::kSlotRtcGetGMTTimeOfDay, read_seconds);
    set_vslot(methods, kpi::kSlotRtcSetGMTTimeOfDay, write_seconds);
    set_vslot(methods, kpi::kSlotRtcGetUTCTimeOfDay, read_utc);
    set_vslot(methods, kpi::kSlotRtcSetUTCTimeOfDay, write_utc);
    set_vslot(methods, kpi::kSlotRtcSetAlarmEnable, alarm);

    auto *instance = static_cast<IOService *>(kpi_IOMallocData(object_bytes));
    if (!instance) return nullptr;
    mem_zero(instance, object_bytes);
    kpi_IORTC_ctor(instance, metadata.as_meta());
    install_vptr(instance, methods);
    kpi_OSMetaClass_instanceConstructed(metadata.as_meta());
    if (kpi_IOService_init(instance, nullptr) && kpi_IOService_attach(instance, provider))
        return instance;
    kpi_IOFreeData(instance, object_bytes);
    return nullptr;
}

// A virtual clock may still have sysctl clients. Keep the references for
// the life of this boot, even if termination is asynchronous.
void retire_previous_clocks(IOService *replacement) noexcept {
    static IOService *retained[8]{};
    constexpr IOOptionBits required = 1;
    for (auto &slot : retained) {
        auto *query = kpi_IOService_serviceMatching("IORTC", nullptr);
        if (!query) return;
        auto *found = kpi_IOService_copyMatchingService(query);
        kpi_OSObject_release(reinterpret_cast<OSObject *>(query));
        if (!found) return;
        if (found == replacement) {
            kpi_OSObject_release(reinterpret_cast<OSObject *>(found));
            return;
        }
        slot = found;
        if (!kpi_IOService_terminate(found, required)) return;
    }
}

} // namespace

bool register_rtc() noexcept {
    if (service) return true;
    int enabled = 1;
    if (kpi_PE_parse_boot_argn("pectin_rtc", &enabled, sizeof enabled) && !enabled) return false;
    if (!mbox::is_ready()) return false;
    uint32_t charge = 0;
    if (bootdev::rtc_charge_microvolts(charge) && !clock.charge(charge))
        klog("[pectin:rtc] firmware did not set battery charging to %u uV\n", charge);
    const auto initial = clock.inspect();
    if (!initial.time.readable) return false;

    auto *resources = kpi_IOService_getResourceService();
    if (!resources) return false;
    if (!write_lock) write_lock = kpi_IOLockAlloc();
    auto *instance = attach_clock(resources);
    if (!instance) return false;
    retire_previous_clocks(instance);
    kpi_IORegistryEntry_setName(instance, name, nullptr);
    kpi_IORegistryEntry_setPropStr(instance, "IOClass", name);
    publish_snapshot(instance, initial);
    kpi_IOService_start(instance, resources);
    kpi_IOService_registerService(instance, 0);
    kpi_IOService_publishResource("IORTC", reinterpret_cast<OSObject *>(instance));
    service = instance;

    char status[64]{};
    format_battery_summary(initial.battery, status, sizeof status);
    klog("[pectin:rtc] DA9091 clock %u seconds, %s\n", initial.time.seconds(), status);
    register_calendar();
    if (has_monotonic) register_schedule(instance);
    if (initial.time.valid()) kpi_clock_initialize_calendar();
    return true;
}

void resume_start() noexcept {
    if (!has_monotonic || !clock.holds_alarm()) return;
    Parked parked{};
    const bool readable = nvstore::read_note(&parked, sizeof parked);
    platform::ScopedIoLock guard(write_lock);
    const auto time = clock.sample();
    if (const uint32_t start = readable ? clock.end_alarm(time, parked) : 0) count_from(start, time);
    else klog("[pectin:rtc] the clock holds an alarm, and no start is saved for it\n");
}

} // namespace pectin::rtc
