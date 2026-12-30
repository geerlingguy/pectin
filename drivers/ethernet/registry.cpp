// Publish en0 early so IOTimeSyncClockManager can obtain the hardware
// address before the rest of the board (including the display) is ready.
#include "eth_rp1_macb.hpp"
#include "rp1.hpp"
#include "power_plane.hpp"
#include "vma2_kpi.hpp"

namespace pectin::eth {
namespace {
constexpr unsigned kProvInstanceSize=0x180, kEthInstanceSize=0x200;
OSObject *alloc_null(const OSMetaClass *) noexcept { return nullptr; }
void dtor_noop(void *) noexcept {}
CustomMetaClass g_eth_ctrl_meta{};
CustomMetaClass g_eth_if_meta{};
uint64_t *g_eth_ctrl_vptr = nullptr;
uint64_t *g_eth_if_vptr = nullptr;
void *g_eth_ctrl_instance = nullptr;
void *g_eth_if_instance = nullptr;

const OSMetaClass *eth_ctrl_getMetaClass(const void *) noexcept { return g_eth_ctrl_meta.as_meta(); }
const OSMetaClass *eth_if_getMetaClass(const void *) noexcept { return g_eth_if_meta.as_meta(); }

bool eth_if_isPrimary(const void *) noexcept { return true; }
bool eth_if_isRegistered(const void *) noexcept { return true; }
void *eth_if_getController(const void *) noexcept { return g_eth_ctrl_instance; }
const char *eth_if_getNamePrefix(const void *) noexcept { return "en"; }
uint32_t eth_if_getUnitNumber(const void *) noexcept { return 0u; }
void *eth_if_getIfnet(const void *) noexcept { return pectin::eth::get_ifnet(); }

bool g_eth_stub_ok = false;

[[gnu::noinline]] bool set_prop_data(void *service, const char *key, const void *bytes, uint32_t len) noexcept {
    OSData *data = kpi_OSData_withBytes(bytes, len);
    if (!data) return false;
    auto *property = reinterpret_cast<OSObject *>(data);
    const bool ok = kpi_IORegistryEntry_setPropObj(service, key, property);
    kpi_OSObject_release(property);
    return ok;
}

bool set_timesync_mac_property(void *service, const uint8_t mac[6]) noexcept {
    return set_prop_data(service, "IOMACAddress", mac, 6u);
}

void set_eth_medium_dict(void *service) noexcept {
    OSDictionary *med_dict = kpi_OSDictionary_withCapacity(1u);
    if (!med_dict) return;
    if (OSDictionary *m1000 = kpi_OSDictionary_withCapacity(1u)) {
        if (OSObject *spd = kpi_OSNumber_withNumber(1000000000ULL, 64u)) {
            kpi_OSDictionary_setObject(m1000, "Speed", spd);
            kpi_OSObject_release(spd);
        }
        kpi_OSDictionary_setObject(med_dict, "1000baseT", reinterpret_cast<OSObject *>(m1000));
        kpi_OSObject_release(reinterpret_cast<OSObject *>(m1000));
    }
    kpi_IORegistryEntry_setPropObj(service, "IOMediumDictionary", reinterpret_cast<OSObject *>(med_dict));
    kpi_OSObject_release(reinterpret_cast<OSObject *>(med_dict));
}

[[gnu::cold, clang::minsize]] void register_timesync_ethernet_stub(IOService *ctrl_parent) noexcept {
    if (g_eth_if_instance) return;
    if (!ctrl_parent) {
        klog("[pectin:ethernet] TimeSync en0 stub: no RP1 provider\n");
        return;
    }
    const int krc = kpi_OSKextLoadKextWithIdentifier("com.apple.iokit.IONetworkingFamily");
    const bool has_eth = (krc == 0) &&
                         (*reinterpret_cast<const volatile uint64_t *>(&kpi_gMetaClass_IOEthernetInterface) != 0ULL);
    if (!has_eth) {
        klog("[pectin:ethernet] IONetworkingFamily load rc=0x%x (skipping stub)\n", krc);
        return;
    }
    void *mod = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    const bool ok = g_eth_ctrl_meta.init("PectinRP1Ethernet", &kpi_gMetaClass_IOService,
                                         kProvInstanceSize, alloc_null) &&
                    g_eth_if_meta.init("PectinRP1EthernetInterface", &kpi_gMetaClass_IOEthernetInterface,
                                       kEthInstanceSize, alloc_null);
    if (mod) kpi_OSMetaClass_postModLoad(mod);
    if (!ok) {
        klog("[pectin:ethernet] TimeSync en0 stub: metaclass init failed\n");
        return;
    }

    g_eth_ctrl_vptr = clone_vtable(kpi_vtable_IOService, kpi::kVtableSlotsIOService);
    g_eth_if_vptr = clone_vtable(kpi_vtable_IOEthernetInterface, kpi::kVtableSlotsIOEthernetInterface);
    if (g_eth_if_vptr) {
        /* PectinRP1EthernetInterface is initialized via IOService::init (not IONetworkInterface::init),
         * so its IONetworkInterface private fields (_ifp, _clientSet, _lock) are NULL.
         * Replace all IOService-range vtable slots (including serializeProperties, handleOpen/Close,
         * message, newUserClient, powerState*, free) with IOService's implementations (at +2 past
         * the ZTV header!) so System Information / Activity Monitor / ioreg never dereference NULL _ifp! */
        const uint32_t svc_slots = (kpi::kVtableSlotsIOService < kpi::kVtableSlotsIOEthernetInterface)
                                       ? kpi::kVtableSlotsIOService
                                       : kpi::kVtableSlotsIOEthernetInterface;
        for (uint32_t i = 0u; i < svc_slots; ++i) {
            g_eth_if_vptr[i] = kpi_vtable_IOService[i + 2u];
        }
    }
    g_eth_ctrl_instance = kpi_IOMallocData(kProvInstanceSize);
    g_eth_if_instance = kpi_IOMallocData(kEthInstanceSize);
    if (!g_eth_ctrl_vptr || !g_eth_if_vptr || !g_eth_ctrl_instance || !g_eth_if_instance) {
        klog("[pectin:ethernet] TimeSync en0 stub: out of memory\n");
        return;
    }

    uint8_t mac[6]{};
    const bool have_mac = pectin::eth::get_mac_address(mac);
    mem_zero(g_eth_ctrl_instance, kProvInstanceSize);
    set_vslot(g_eth_ctrl_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_eth_ctrl_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_eth_ctrl_vptr, kpi::kSlotGetMetaClass, eth_ctrl_getMetaClass);
    // IONetworkController::systemWillShutdown has the driver stop before power-off and restart.
    set_vslot(g_eth_ctrl_vptr, kpi::kSlotSystemWillShutdown, +[](void *self, uint32_t specifier) noexcept {
        if (power::stopping(specifier)) pectin::eth::shutdown();
        kpi_IOService_systemWillShutdown(static_cast<IOService *>(self), specifier);
    });
    // The messages for sleep and wake leave out a wake with the screen off. The power state doesn't.
    set_vslot(g_eth_ctrl_vptr, kpi::kSlotSetPowerState, +[](void *, uint64_t state, IOService *) noexcept -> IOReturn {
        pectin::eth::set_power(state != 0);
        return kIOReturnSuccess;   // kIOPMAckImplied
    });
    // IOEthernetInterface takes the setting from here too.
    set_vslot(g_eth_ctrl_vptr, kpi::kSlotSetAggressiveness, +[](void *, uint64_t type, uint64_t level) noexcept -> IOReturn {
        constexpr uint64_t ethernet_wake_on_lan = 4, magic_packet = 1;   // kPMEthernetWakeOnLANSettings
        if (type == ethernet_wake_on_lan) pectin::eth::set_wake_on_lan(level & magic_packet);
        return kIOReturnSuccess;
    });
    auto *ctrl = static_cast<IOService *>(g_eth_ctrl_instance);
    kpi_IOService_ctor(ctrl, g_eth_ctrl_meta.as_meta());
    install_vptr(ctrl, g_eth_ctrl_vptr);
    kpi_OSMetaClass_instanceConstructed(g_eth_ctrl_meta.as_meta());
    if (!kpi_IOService_init(ctrl, nullptr)) {
        klog("[pectin:ethernet] TimeSync en0 stub: controller init failed\n");
        return;
    }
    kpi_IORegistryEntry_setName(ctrl, "ethernet", nullptr);
    kpi_IORegistryEntry_setPropStr(ctrl, "IOClass", "PectinRP1Ethernet");
    // SPPCIReporter prefers a child's model over its parent's. Only the
    // PCI endpoint owns the model shared by all RP1 functions.
    kpi_IORegistryEntry_setPropStr(ctrl, "CFBundleIdentifier", "com.raspberrypi.driver.RP1Ethernet");
    if (have_mac && !set_timesync_mac_property(ctrl, mac)) {
        klog("[pectin:ethernet] TimeSync en0 stub: failed to set controller MAC\n");
    }
    kpi_IORegistryEntry_setPropBool(ctrl, "IOBuiltin", true);
    kpi_IORegistryEntry_setPropU64(ctrl, "IOLinkStatus", 3ULL, 32u);
    kpi_IORegistryEntry_setPropU64(ctrl, "IOLinkSpeed", 1000000000ULL, 64u);
    set_eth_medium_dict(ctrl);
    if (!kpi_IOService_attach(ctrl, ctrl_parent)) {
        klog("[pectin:ethernet] TimeSync en0 stub: controller attach failed\n");
        return;
    }
    kpi_IOService_start(ctrl, ctrl_parent);
    if (!power::join(ctrl)) klog("[pectin:ethernet] not in the power plane: DMA keeps running at shutdown\n");
    kpi_IOService_registerService(ctrl, 0u);
    mem_zero(g_eth_if_instance, kEthInstanceSize);
    set_vslot(g_eth_if_vptr, kpi::kSlotDtorD1, dtor_noop);
    set_vslot(g_eth_if_vptr, kpi::kSlotDtorD0, dtor_noop);
    set_vslot(g_eth_if_vptr, kpi::kSlotGetMetaClass, eth_if_getMetaClass);
    set_vslot(g_eth_if_vptr, kpi::kSlotEthIsPrimary, eth_if_isPrimary);
    set_vslot(g_eth_if_vptr, kpi::kSlotEthIsRegistered, eth_if_isRegistered);
    set_vslot(g_eth_if_vptr, kpi::kSlotEthGetController, eth_if_getController);
    set_vslot(g_eth_if_vptr, kpi::kSlotEthGetNamePrefix, eth_if_getNamePrefix);
    set_vslot(g_eth_if_vptr, kpi::kSlotEthGetUnitNumber, eth_if_getUnitNumber);
    set_vslot(g_eth_if_vptr, kpi::kSlotEthGetIfnet, eth_if_getIfnet);
    auto *eth = static_cast<IOService *>(g_eth_if_instance);
    kpi_IOEthernetInterface_ctor(eth, g_eth_if_meta.as_meta());
    install_vptr(eth, g_eth_if_vptr);
    kpi_OSMetaClass_instanceConstructed(g_eth_if_meta.as_meta());
    if (!kpi_IOService_init(eth, nullptr)) {
        klog("[pectin:ethernet] TimeSync en0 stub: interface init failed\n");
        return;
    }
    kpi_IORegistryEntry_setName(eth, "en0", nullptr);
    kpi_IORegistryEntry_setPropStr(eth, "IOClass", "PectinRP1EthernetInterface");
    kpi_IORegistryEntry_setPropStr(eth, "BSD Name", "en0");
    if (!kpi_IORegistryEntry_setPropStr(eth, "IOInterfaceNamePrefix", eth_if_getNamePrefix(eth))) {
        klog("[pectin:ethernet] TimeSync en0 stub: interface prefix property failed\n");
        return;
    }
    kpi_IORegistryEntry_setPropU64(eth, "IOInterfaceUnit", 0ULL, 32u);
    // IONetworkInterface::setUnitNumber publishes both. Apps find the machine's own MAC by this flag.
    kpi_IORegistryEntry_setPropBool(eth, "IOPrimaryInterface", eth_if_isPrimary(eth));
    kpi_IORegistryEntry_setPropU64(eth, "IOInterfaceType", 6ULL, 32u);
    kpi_IORegistryEntry_setPropU64(eth, "IOMaxTransferUnit", 1500ULL, 32u);
    if (have_mac && !set_timesync_mac_property(eth, mac)) {
        klog("[pectin:ethernet] TimeSync en0 stub: failed to set interface MAC\n");
    }
    kpi_IORegistryEntry_setPropBool(eth, "IOBuiltin", true);
    if (!kpi_IOService_attach(eth, ctrl)) {
        klog("[pectin:ethernet] TimeSync en0 stub: interface attach failed\n");
        return;
    }
    kpi_IOService_start(eth, ctrl);
    kpi_IOService_registerService(eth, 0u);
    g_eth_stub_ok = true;
}
} // namespace

bool register_timesync_stub() noexcept {
    register_timesync_ethernet_stub(rp1::provider());
    return g_eth_stub_ok;
}

void update_timesync_mac(const uint8_t mac[6]) noexcept {
    if (!g_eth_stub_ok) return;
    const bool controller_ok = set_timesync_mac_property(g_eth_ctrl_instance, mac);
    const bool interface_ok = set_timesync_mac_property(g_eth_if_instance, mac);
    if (controller_ok && interface_ok) {
        klog("[pectin:ethernet] Published hardware MAC on TimeSync en0 stub\n");
    } else {
        klog("[pectin:ethernet] TimeSync en0 stub: failed to update MAC (controller=%u interface=%u)\n",
             controller_ok, interface_ok);
    }
}

void update_timesync_mtu(uint32_t mtu) noexcept {
    if (!g_eth_stub_ok) return;
    kpi_IORegistryEntry_setPropU64(g_eth_if_instance, "IOMaxTransferUnit", mtu, 32u);
}

void update_timesync_link(bool up, uint32_t speed_mbps) noexcept {
    if (!g_eth_stub_ok || !g_eth_ctrl_instance) return;
    auto *ctrl = static_cast<IOService *>(g_eth_ctrl_instance);
    kpi_IORegistryEntry_setPropU64(ctrl, "IOLinkStatus", up ? 3ULL : 1ULL, 32u);
    kpi_IORegistryEntry_setPropU64(ctrl, "IOLinkSpeed",
                                   up ? static_cast<uint64_t>(speed_mbps) * 1000000ULL : 0ULL, 64u);
}

} // namespace pectin::eth
