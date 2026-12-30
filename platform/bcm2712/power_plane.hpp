#pragma once
#include "vma2_kpi.hpp"

namespace pectin {
struct OSSymbol;
}

namespace pectin::power {

// IOPMPowerState of 26B131 (96 bytes, see AppleUSBHostController::_sDefaultPowerStates).
struct State {
    uint64_t version, capabilities, output, input, static_power, order;
    uint64_t power_to_attain, time_to_attain, settle_up, time_to_lower, settle_down, budget;
};
static_assert(sizeof(State) == 0x60u);

// systemWillShutdown specifiers: kIOMessageSystemWillPowerOff and kIOMessageSystemWillRestart.
inline constexpr uint32_t will_power_off = 0xe0000250u, will_restart = 0xe0000310u;
// kIOMessageSystemWillSleep, WillNotSleep and WillPowerOn, the first message after a sleep.
inline constexpr uint32_t will_sleep = 0xe0000280u, will_not_sleep = 0xe0000290u, will_wake = 0xe0000320u;

constexpr bool stopping(uint32_t specifier) noexcept {
    return specifier == will_power_off || specifier == will_restart;
}

} // namespace pectin::power

extern "C" {
void kpi_IOService_PMinit(pectin::IOService *);
void kpi_IOService_joinPMtree(pectin::IOService *parent, pectin::IOService *child);
pectin::IOService *kpi_IOService_getPMRootDomain();
pectin::IOReturn kpi_IOService_registerPowerDriver(pectin::IOService *self, pectin::IOService *driver,
                                                   pectin::power::State *states, unsigned long count);
void kpi_IOService_makeUsable(pectin::IOService *);
pectin::IOReturn kpi_IOService_addPowerChild(pectin::IOService *parent, pectin::IOService *child);
void kpi_IOService_systemWillShutdown(pectin::IOService *, pectin::IOOptionBits specifier);
const pectin::OSSymbol *kpi_OSSymbol_withCString(const char *);
// Hands the power settings named in a null-terminated list to a driver, as pmset and powerd change them.
pectin::IOReturn kpi_IOPMrootDomain_registerPMSettingController(
    pectin::IOService *root, const pectin::OSSymbol *settings[],
    pectin::IOReturn (*changed)(pectin::OSObject *target, const pectin::OSSymbol *, pectin::OSObject *value, uintptr_t),
    pectin::OSObject *target, uintptr_t context, pectin::OSObject **handle);
void *kpi_registerPrioritySleepWakeInterest(
    pectin::IOReturn (*handler)(void *target, void *context, uint32_t type, pectin::IOService *, void *argument,
                                unsigned long size),
    void *target, void *context);
}

namespace pectin::power {

// IOPMrootDomain calls systemWillShutdown on every service of the power plane
// before it powers off or restarts, as on a Mac. A service that overrides it
// must call kpi_IOService_systemWillShutdown when done, which acknowledges it.
// One that needs no power from its parent stays on while the system sleeps.
inline bool join(IOService *service, bool on_in_sleep = false) noexcept {
    const State states[2] = {
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {1, 0x8002u, 2, on_in_sleep ? 0u : 2u, 0, 0, 0, 0, 0, 0, 0, 0},   // kIOPMPowerOn | kIOPMDeviceUsable
    };
    IOService *root = kpi_IOService_getPMRootDomain();
    if (!service || !root) return false;
    kpi_IOService_PMinit(service);
    kpi_IOService_joinPMtree(root, service);
    if (kpi_IOService_registerPowerDriver(service, service, const_cast<State *>(states), 2u) != kIOReturnSuccess)
        return false;
    kpi_IOService_makeUsable(service);
    return true;
}

} // namespace pectin::power
