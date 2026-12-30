#pragma once
#include "power_plane.hpp"
#include "service_class.hpp"
#include "uart_log.hpp"

extern "C" pectin::IOService *kpi_IOService_getProvider(const pectin::IOService *);

namespace pectin::apple_usb {

// USB keeps running while the board sleeps, so that a key press can end the sleep.
//
// A service follows all its power parents together (IOService::handlePowerDomainWillChangeTo
// combines their flags). IOPCIBridge, its devices and every USB service below ask for
// kIOPMPowerOn. With one more parent that always offers it, macOS never powers them down.
class StaysOn {
    static constexpr uint32_t kInstanceBytes = 0x180;
    static inline ServiceClass<kInstanceBytes> service{};

    static bool define() noexcept {
        void *module = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
        if (!module) return false;
        const bool named = service.type.init("PectinUSBPower", &kpi_gMetaClass_IOService, kInstanceBytes,
                                             [](const OSMetaClass *) -> OSObject * { return nullptr; });
        if (kpi_OSMetaClass_postModLoad(module) != 0 || !named) return false;
        return service.prepare(kpi_vtable_IOService, kpi::kVtableSlotsIOService, [](uint64_t *methods) {
            const auto keep = +[](void *) noexcept {};
            set_vslot(methods, kpi::kSlotDtorD1, keep);
            set_vslot(methods, kpi::kSlotDtorD0, keep);
            set_vslot(methods, kpi::kSlotGetMetaClass,
                      +[](const void *) noexcept -> const OSMetaClass * { return service.type.as_meta(); });
        });
    }

public:
    // The provider of a USB controller's PCI device is the bridge.
    static bool keep(IOService *pci_device) noexcept {
        auto *bridge = kpi_IOService_getProvider(pci_device);
        auto *resources = kpi_IOService_getResourceService();
        if (!bridge || !kpi_OSMetaClassBase_metaCast(bridge, "IOPCIBridge") || !resources || !define()) return false;
        auto *node = service.create(kpi_IOService_ctor);
        if (!node || !kpi_IOService_init(node, nullptr)) return false;
        kpi_IORegistryEntry_setName(node, "PectinUSBPower", nullptr);
        return kpi_IOService_attach(node, resources) && kpi_IOService_start(node, resources) &&
               power::join(node, true) && kpi_IOService_addPowerChild(node, bridge) == kIOReturnSuccess;
    }
};

// Calls of kernel/shim/el2.c about an interrupt
inline uint64_t sleep_call(uint64_t id, uint32_t intid, bool on = true) noexcept {
    register uint64_t x0 __asm__("x0") = id;
    register uint64_t x1 __asm__("x1") = intid;
    register uint64_t x2 __asm__("x2") = on;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    return x0;
}
inline bool ends_sleep(uint32_t intid, bool on = true) noexcept { return sleep_call(0x77770009ULL, intid, on) == 0; }
inline bool ended_sleep(uint32_t intid) noexcept { return sleep_call(0x7777000aULL, intid) == 1; }
// An event that macOS has already taken while it falls asleep: the next sleep ends at once.
inline void ends_next_sleep(uint32_t intid, bool on) noexcept { (void)sleep_call(0x7777000bULL, intid, on); }

} // namespace pectin::apple_usb
