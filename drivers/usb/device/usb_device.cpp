// The USB-C port as a USB device. Apple's IOUSBDeviceFamily answers the host and its NCM function carries the
// network, as on a Mac. This driver adds the controller: it sets up the DWC2 and moves the data.

#include "boot_device.hpp"
#include "dwc2.hpp"
#include "eth_rp1_macb.hpp"
#include "platform.hpp"
#include "port.hpp"
#include "usb_device.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"

inline void *operator new(size_t, void *memory) noexcept { return memory; }

namespace pectin::usb::port {
namespace {

struct IOWorkLoop;
struct IOEventSource;
struct IOFilterInterruptEventSource;
struct ControlRequest;

// _IOUSBDeviceIORequestTag. next, status and actual belong to the controller's driver.
struct Request {
    uint32_t address, unused0;
    IOMemoryDescriptor *memory;
    uint64_t unused1[2];
    Request *next;
    IOReturn status;
    uint32_t timeout;
    uint64_t flags, unused2;
    uint64_t length;
    uint32_t actual, unused3;
    void *completion[3];
};
static_assert(sizeof(Request) == 104 && offsetof(Request, memory) == 8 && offsetof(Request, next) == 32 &&
              offsetof(Request, status) == 40 && offsetof(Request, length) == 64 && offsetof(Request, actual) == 72);

extern "C" {
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
OSObject *kpi_OSArray_getObject(const OSArray *, unsigned);
IOWorkLoop *kpi_IOWorkLoop_workLoop();
IOReturn kpi_IOWorkLoop_addEventSource(IOWorkLoop *, IOEventSource *);
IOFilterInterruptEventSource *kpi_IOFilterInterruptEventSource_create(
    OSObject *owner, void (*action)(OSObject *, IOFilterInterruptEventSource *, int),
    bool (*filter)(OSObject *, IOFilterInterruptEventSource *), IOService *provider, int index);
void kpi_IOInterruptEventSource_enable(IOFilterInterruptEventSource *);
void kpi_IOInterruptEventSource_disable(IOFilterInterruptEventSource *);
void kpi_IOWorkLoop_removeEventSource(IOWorkLoop *, IOEventSource *);
void kpi_IOService_detach(IOService *, IOService *provider);
IOReturn kpi_IOService_changePowerStateTo(void *, unsigned long);
extern const uint64_t kpi_vtable_IOUSBDeviceController[];
extern const OSMetaClass kpi_gMetaClass_IOUSBDeviceController;
extern const OSMetaClass kpi_gMetaClass_IOUSBDevicePipe;
void kpi_IOUSBDeviceController_ctor(void *, const OSMetaClass *);
bool kpi_IOUSBDeviceController_start(void *, IOService *);
void kpi_IOUSBDeviceController_readyForHost(void *);
void kpi_IOUSBDeviceController_completeEndpointIO(void *, Request *);
void kpi_IOUSBDeviceController_handleUSBReset(void *);
void kpi_IOUSBDeviceController_handleUSBConnectionDone(void *);
void kpi_IOUSBDeviceController_handleUSBSoftDisconnect(void *);
unsigned long kpi_IOUSBDeviceController_defaultPowerState(void *);
void kpi_IOUSBDeviceControlRequest_inputSetupPacket(ControlRequest *, const uint8_t *);
void kpi_IOUSBDeviceControlRequest_processSetupPacket(ControlRequest *);
void kpi_IOUSBDeviceControlRequest_inputDataPacket(ControlRequest *, const uint8_t *, uint64_t);
void kpi_IOUSBDeviceControlRequest_reset(ControlRequest *);
unsigned kpi_IOUSBDeviceInterface_getAlternateSettingCount(const void *);
unsigned kpi_IOUSBDeviceInterface_getPipeCountForAlternateSetting(void *, uint8_t);
void *kpi_IOUSBDeviceInterface_getPipeForAlternateSetting(void *, int, uint8_t);
int kpi_IOUSBDevicePipe_getDirection(void *);
}

constexpr const char *kFamily = "com.apple.iokit.IOUSBDeviceFamily";
constexpr const char *kClass = "PectinUSBDeviceController";
constexpr uint32_t kClassBytes = 1096; // of IOUSBDeviceController
constexpr uint32_t kControlRequest = 488, kOnBus = 992;
constexpr unsigned kMaxEndpointIds = 32;
constexpr unsigned long kSuspended = 2; // power state
constexpr uint32_t kFirmwareUsbDevice = 3;
constexpr IOReturn kOverrun = static_cast<IOReturn>(0xe00002e8u);

// IOUSBDeviceControlRequest's state: which packet comes next on endpoint 0
constexpr uint32_t kDataFromHost = 5, kMoreDataFromHost = 6, kEndFromHost = 8;

struct Bus : MmioRegion {
    void barrier() const noexcept { platform::dsb_sy(); }
    void delay(unsigned us) const noexcept { kpi_IODelay(us); }
    void sleep(unsigned ms) const noexcept { kpi_IOSleep(ms); }
};

struct Client {
    void load(Request &, uint32_t offset, uint8_t *to, uint32_t length) noexcept;
    void store(Request &, const uint8_t *from, uint32_t length) noexcept;
    void finish(Request &, dwc2::Result) noexcept;
    void bus_reset() noexcept;
    void unplugged() noexcept { bus_reset(); }
    void enumerated(dwc2::Speed) noexcept;
    void idle(bool) noexcept;
    void setup(const uint8_t (&)[8]) noexcept;
    void control(const uint8_t *, uint32_t length) noexcept;
    void failed(uint8_t address) noexcept;
};
using Controller = dwc2::Controller<Bus, Client, Request>;

struct State {
    Bus bus;
    platform::UncachedDmaRegion memory;
    alignas(Controller) uint8_t core[sizeof(Controller)];
    IOWorkLoop *loop;
    CustomMetaClass meta;
    uint8_t *object;
    dwc2::Speed speed;
    bool enumerated, suspended, reported;
};
constinit State g{};
constinit Client client{};

Controller &core() noexcept { return *reinterpret_cast<Controller *>(g.core); }
template<class T> T &field(uint32_t offset) noexcept { return *reinterpret_cast<T *>(g.object + offset); }
ControlRequest *control_request() noexcept { return field<ControlRequest *>(kControlRequest); }
uint32_t control_state() noexcept { return reinterpret_cast<const uint32_t *>(control_request())[3]; }

// The controller reports to Apple's classes. All of it runs on the work loop.

void Client::load(Request &r, uint32_t offset, uint8_t *to, uint32_t length) noexcept {
    if (length) kpi_IOMemoryDescriptor_readBytes(r.memory, offset, to, length);
}
void Client::store(Request &r, const uint8_t *from, uint32_t length) noexcept {
    if (length) kpi_IOMemoryDescriptor_writeBytes(r.memory, 0, from, length);
}
void Client::finish(Request &r, dwc2::Result result) noexcept {
    if (r.memory) kpi_IOGeneralMemoryDescriptor_complete(r.memory, 0);
    r.status = result == dwc2::Result::done      ? kIOReturnSuccess
               : result == dwc2::Result::aborted ? kIOReturnAborted
                                                 : kOverrun;
    kpi_IOUSBDeviceController_completeEndpointIO(g.object, &r);
}
void Client::bus_reset() noexcept {
    idle(false);
    g.enumerated = false;
    kpi_IOUSBDeviceControlRequest_reset(control_request());
    kpi_IOUSBDeviceController_handleUSBReset(g.object);
}
void Client::enumerated(dwc2::Speed speed) noexcept {
    g.speed = speed;
    g.enumerated = true;
    kpi_IOUSBDeviceController_handleUSBConnectionDone(g.object);
}
// The host stops the bus when it sleeps. An unused port is just as quiet, which isn't sleep.
void Client::idle(bool idle) noexcept {
    if (idle == g.suspended || (idle && !g.enumerated)) return;
    g.suspended = idle;
    kpi_IOService_changePowerStateTo(
        g.object, idle ? kSuspended : kpi_IOUSBDeviceController_defaultPowerState(g.object));
}
void Client::setup(const uint8_t (&packet)[8]) noexcept {
    kpi_IOUSBDeviceControlRequest_inputSetupPacket(control_request(), packet);
    kpi_IOUSBDeviceControlRequest_processSetupPacket(control_request());
}
void Client::control(const uint8_t *data, uint32_t length) noexcept {
    const uint32_t state = control_state();
    if (state != kDataFromHost && state != kMoreDataFromHost && state != kEndFromHost) return;
    kpi_IOUSBDeviceControlRequest_inputDataPacket(control_request(), data, length);
    if (control_state() == kDataFromHost || control_state() == kMoreDataFromHost) core().expect_control();
}
void Client::failed(uint8_t address) noexcept {
    klog("[pectin:usb-c] memory access failed on endpoint %#x\n", address);
}

void interrupt_action(OSObject *, IOFilterInterruptEventSource *, int) noexcept {
    if (!field<bool>(kOnBus)) return;
    core().service();
    if (field<bool>(kOnBus)) core().interrupts();
}
bool interrupt_filter(OSObject *, IOFilterInterruptEventSource *) noexcept {
    if (!core().pending()) return false;
    core().quiet();
    return true;
}

// PectinUSBDeviceController: what IOUSBDeviceController leaves to the hardware

OSObject *no_factory(const OSMetaClass *) noexcept { return nullptr; }
void keep(void *) noexcept {}
const OSMetaClass *get_meta_class(const void *) noexcept { return g.meta.as_meta(); }
IOWorkLoop *get_work_loop(const void *) noexcept { return g.loop; }

// Apple calls this once its network driver is ready, before and after sleep, and before a restart.
IOReturn go_on_bus(void *, bool on) noexcept {
    auto &on_bus = field<bool>(kOnBus);
    if (on == on_bus) return kIOReturnSuccess;
    g.enumerated = g.suspended = false;
    g.speed = dwc2::Speed::high;
    if (!on) {
        on_bus = false;
        core().disconnect();
        for (uint8_t n = 1; n < 16; ++n) {
            core().deactivate(n);
            core().deactivate(n | dwc2::in);
        }
        return kIOReturnSuccess;
    }
    if (!core().start()) {
        klog("[pectin:usb-c] the controller did not start\n");
        return kIOReturnNotReady;
    }
    on_bus = true;
    core().connect();
    if (!g.reported) {
        g.reported = true;
        klog("[pectin:usb-c] DWC2 %08x, built with %08x %08x %08x %08x, USB power %s\n", g.bus.rd32(dwc2::reg::id),
             g.bus.rd32(dwc2::reg::hardware2 - 4), g.bus.rd32(dwc2::reg::hardware2),
             g.bus.rd32(dwc2::reg::hardware3), g.bus.rd32(dwc2::reg::hardware4),
             core().session_valid() ? "seen" : "not seen");
    }
    return kIOReturnSuccess;
}
IOReturn soft_disconnect(void *self, int) noexcept {
    if (field<bool>(kOnBus)) kpi_IOUSBDeviceController_handleUSBSoftDisconnect(self);
    return kIOReturnSuccess;
}
void re_enumerate(void *self) noexcept { soft_disconnect(self, 0); }
bool accessory_cable(void *) noexcept { return false; }
int connection_speed(void *) noexcept { return static_cast<int>(g.speed); }
// The configuration doesn't offer remote wakeup.
IOReturn remote_wake(void *) noexcept { return kIOReturnUnsupported; }

IOReturn address_before_status(void *, int address) noexcept {
    core().set_address(static_cast<uint8_t>(address));
    return kIOReturnSuccess;
}
IOReturn address_after_status(void *, int) noexcept { return kIOReturnSuccess; }

IOReturn activate_endpoint(void *, int address, int type, int packet, int, int) noexcept {
    return core().activate(static_cast<uint8_t>(address), static_cast<dwc2::Type>(type),
                           static_cast<uint32_t>(packet)) ? kIOReturnSuccess : kIOReturnNoResources;
}
IOReturn deactivate_endpoint(void *, int address) noexcept {
    return core().deactivate(static_cast<uint8_t>(address)) ? kIOReturnSuccess
                                                            : static_cast<IOReturn>(0xe00002e2u);
}
IOReturn stall_endpoint(void *, int address, bool on) noexcept {
    core().stall(static_cast<uint8_t>(address), on);
    return kIOReturnSuccess;
}
bool endpoint_stalled(void *, int address) noexcept { return core().stalled(static_cast<uint8_t>(address)); }
IOReturn abort_endpoint(void *, int address) noexcept {
    core().abort(static_cast<uint8_t>(address));
    return kIOReturnSuccess;
}
IOReturn reset_toggle(void *, int address) noexcept {
    core().reset_toggle(static_cast<uint8_t>(address));
    return kIOReturnSuccess;
}
IOReturn prepare_configuration(void *, OSArray *) noexcept { return kIOReturnSuccess; }

// One byte for each pipe, in the order of the interfaces and their settings. Settings of an interface share
// endpoints, since only one is active at a time.
IOReturn endpoint_ids(void *, OSArray *interfaces, uint8_t *ids) noexcept {
    unsigned used[2]{}, count = 0;
    for (unsigned i = 0; auto *interface = kpi_OSArray_getObject(interfaces, i); ++i) {
        unsigned most[2]{};
        const unsigned settings = kpi_IOUSBDeviceInterface_getAlternateSettingCount(interface);
        for (unsigned s = 0; s < settings; ++s) {
            const auto setting = static_cast<uint8_t>(s);
            unsigned here[2]{};
            const unsigned pipes = kpi_IOUSBDeviceInterface_getPipeCountForAlternateSetting(interface, setting);
            for (unsigned p = 0; p < pipes; ++p) {
                auto *pipe = kpi_IOUSBDeviceInterface_getPipeForAlternateSetting(interface, static_cast<int>(p), setting);
                if (!pipe || count == kMaxEndpointIds) return kIOReturnNoResources;
                const unsigned in = kpi_IOUSBDevicePipe_getDirection(pipe) == 1;
                ids[count++] = static_cast<uint8_t>((used[in] + ++here[in]) | (in ? dwc2::in : 0));
            }
            for (unsigned d = 0; d < 2; ++d) if (here[d] > most[d]) most[d] = here[d];
        }
        for (unsigned d = 0; d < 2; ++d) used[d] += most[d];
    }
    return kIOReturnSuccess;
}

IOBufferMemoryDescriptor *create_buffer(void *, uint32_t options, uint64_t length) noexcept {
    return kpi_IOBufferMemoryDescriptor_withOptions(options, length, 1);
}

IOReturn io_gated(void *, Request *request) noexcept {
    if (!field<bool>(kOnBus)) return kIOReturnNotReady;
    if (request->memory)
        if (const auto error = kpi_IOGeneralMemoryDescriptor_prepare(request->memory, 0)) return error;
    if (core().submit(static_cast<uint8_t>(request->address), *request)) return kIOReturnSuccess;
    if (request->memory) kpi_IOGeneralMemoryDescriptor_complete(request->memory, 0);
    return kIOReturnError;
}

void control_state_changed(void *, uint32_t, uint32_t state) noexcept {
    if (state == kDataFromHost || state == kMoreDataFromHost || state == kEndFromHost) core().expect_control();
}

bool make_class() noexcept {
    const int loaded = kpi_OSKextLoadKextWithIdentifier(kFamily);
    const auto *parent = &kpi_gMetaClass_IOUSBDeviceController;
    if (loaded || kpi_OSMetaClass_getClassSize(parent) != kClassBytes) {
        klog("[pectin:usb-c] IOUSBDeviceFamily did not load: %#x\n", loaded);
        return false;
    }
    void *module = kpi_OSMetaClass_preModLoad(kFamily);
    if (!module) return false;
    const bool ready = g.meta.init(kClass, parent, kClassBytes, no_factory);
    if (kpi_OSMetaClass_postModLoad(module) || !ready) return false;
    auto *table = clone_vtable(kpi_vtable_IOUSBDeviceController, kpi::kVtableSlotsIOUSBDeviceController);
    if (!table) return false;
    set_vslot(table, kpi::kSlotDtorD1, keep);
    set_vslot(table, kpi::kSlotDtorD0, keep);
    set_vslot(table, kpi::kSlotGetMetaClass, get_meta_class);
    set_vslot(table, kpi::kSlotGetWorkLoop, get_work_loop);
    set_vslot(table, kpi::kSlotUsbDevSoftDisconnect, soft_disconnect);
    set_vslot(table, kpi::kSlotUsbDevGoOnBus, go_on_bus);
    set_vslot(table, kpi::kSlotUsbDevAccessoryCable, accessory_cable);
    set_vslot(table, kpi::kSlotUsbDevStallEndpoint, stall_endpoint);
    set_vslot(table, kpi::kSlotUsbDevAbortEndpoint, abort_endpoint);
    set_vslot(table, kpi::kSlotUsbDevAddressBeforeStatus, address_before_status);
    set_vslot(table, kpi::kSlotUsbDevAddressAfterStatus, address_after_status);
    set_vslot(table, kpi::kSlotUsbDevConnectionSpeed, connection_speed);
    set_vslot(table, kpi::kSlotUsbDevEndpointIds, endpoint_ids);
    set_vslot(table, kpi::kSlotUsbDevPrepareConfiguration, prepare_configuration);
    set_vslot(table, kpi::kSlotUsbDevActivateEndpoint, activate_endpoint);
    set_vslot(table, kpi::kSlotUsbDevDeactivateEndpoint, deactivate_endpoint);
    set_vslot(table, kpi::kSlotUsbDevCreateBuffer, create_buffer);
    set_vslot(table, kpi::kSlotUsbDevEndpointStalled, endpoint_stalled);
    set_vslot(table, kpi::kSlotUsbDevResetToggle, reset_toggle);
    set_vslot(table, kpi::kSlotUsbDevReEnumerate, re_enumerate);
    set_vslot(table, kpi::kSlotUsbDevRemoteWake, remote_wake);
    set_vslot(table, kpi::kSlotUsbDevControlState, control_state_changed);
    set_vslot(table, kpi::kSlotUsbDevIoGated, io_gated);

    void *object = kpi_IOMallocData(kClassBytes);
    if (!object) return false;
    mem_zero(object, kClassBytes);
    kpi_IOUSBDeviceController_ctor(object, g.meta.as_meta());
    install_vptr(object, table);
    kpi_OSMetaClass_instanceConstructed(g.meta.as_meta());
    if (!kpi_IOService_init(static_cast<IOService *>(object), nullptr)) return false;
    g.object = static_cast<uint8_t *>(object);
    return true;
}

// The port's description belongs on the nub that the controller attaches to. IOUSBDeviceController reads it from
// there, not from itself, and Apple's network function looks from the bottom up.
constexpr const char *kDescription[] = {
    "vendor-id",      "product-id",           "product-version",    "manufacturer-string",
    "product-string", "configuration-string", "device-mac-address", "host-mac-address"};

void put(IOService *port, const char *key, const void *bytes, unsigned length) noexcept {
    if (auto *data = kpi_OSData_withBytes(bytes, length)) {
        kpi_IORegistryEntry_setPropObj(port, key, reinterpret_cast<OSObject *>(data));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(data));
    }
}
void put(IOService *port, const char *key, uint32_t value) noexcept { put(port, key, &value, sizeof value); }
template<unsigned N>
void put(IOService *port, const char *key, const char (&text)[N]) noexcept { put(port, key, text, N); }

// The serial number is missing here, since Apple takes the Mac's own.
void describe(IOService *port, const uint8_t (&device)[6], const uint8_t (&host)[6]) noexcept {
    // "Raspberry Pi USB Ethernet gadget", https://github.com/raspberrypi/usb-pid. Raspberry Pi OS uses releases 1
    // and 2 with other functions, and Windows remembers the functions of a release.
    put(port, "vendor-id", 0x2e8a);
    put(port, "product-id", 0x0013);
    put(port, "product-version", 0x0300);
    put(port, "manufacturer-string", "Raspberry Pi Ltd.");
    if (auto *product = kpi_IOBSDRegistryEntryForDeviceTree("/product")) {
        auto *name = kpi_IORegistryEntry_copyProperty(product, "product-name");
        if (name && kpi_OSMetaClassBase_metaCast(name, "OSData")) {
            const auto *data = reinterpret_cast<const OSData *>(name);
            char text[32];
            put(port, "product-string", text,
                model(text, static_cast<const char *>(kpi_OSData_getBytesNoCopy(data)), kpi_OSData_getLength(data)));
        }
        if (name) kpi_OSObject_release(name);
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(product));
    }
    // Only the network. Its interrupt endpoint stays on, since Windows and Linux wait for the link through it.
    put(port, "configuration-string", "ncmBringup");
    put(port, "device-mac-address", device, sizeof device);
    put(port, "host-mac-address", host, sizeof host);
}
void forget(IOService *port) noexcept {
    for (const auto *key : kDescription) kpi_IORegistryEntry_removeProperty(port, key);
}

bool route_interrupt() noexcept {
    register uint64_t call __asm__("x0") = 0x77770008;
    register uint64_t line __asm__("x1") = interrupt;
    register uint64_t on __asm__("x2") = 1;
    __asm__ volatile("hvc #0" : "+r"(call) : "r"(line), "r"(on) : "memory");
    return call == 0;
}

const char *bring_up() noexcept {
    uint8_t board[6], device[6], host[6];
    if (!eth::get_mac_address(board) || !addresses(board, device, host)) return "the board has no Ethernet address";
    for_apple(device);
    for_apple(host);

    if (!mbox::power_on(kFirmwareUsbDevice)) return "the firmware did not accept the power request";
    if (!g.bus.map(base, bytes)) return "could not map its registers";
    const auto hardware = dwc2::probe(g.bus);
    if (!hardware.usable) {
        klog("[pectin:usb-c] unexpected controller %08x\n", hardware.id);
        return "unknown controller";
    }
    // The controller addresses 32 bits, but Apple's network buffers can lie anywhere.
    if (!g.memory.alloc(dwc2::memory_bytes, 4096, 0xffffffff)) return "no memory below 4 GB";
    new (g.core) Controller(g.bus, client, hardware,
                            {g.memory.as<uint8_t>(), static_cast<uint32_t>(g.memory.phys)});

    auto *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/usb-c");
    auto *provider = entry ? static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService")) : nullptr;
    g.speed = dwc2::Speed::high;
    g.loop = kpi_IOWorkLoop_workLoop();
    if (!provider || !g.loop || !make_class()) return "could not create the service";
    kpi_IORegistryEntry_setName(g.object, kClass, nullptr);
    kpi_IORegistryEntry_setPropStr(g.object, "IOClass", kClass);

    auto *source = kpi_IOFilterInterruptEventSource_create(reinterpret_cast<OSObject *>(g.object), interrupt_action,
                                                           interrupt_filter, provider, 0);
    if (!source || kpi_IOWorkLoop_addEventSource(g.loop, reinterpret_cast<IOEventSource *>(source)) ||
        !route_interrupt())
        return "could not route its interrupt";
    kpi_IOInterruptEventSource_enable(source);
    auto *service = reinterpret_cast<IOService *>(g.object);
    describe(provider, device, host);
    const bool attached = kpi_IOService_attach(service, provider);
    if (!attached || !kpi_IOUSBDeviceController_start(g.object, provider)) {
        kpi_IOInterruptEventSource_disable(source);
        kpi_IOWorkLoop_removeEventSource(g.loop, reinterpret_cast<IOEventSource *>(source));
        if (attached) kpi_IOService_detach(service, provider);
        forget(provider);
        return "the service did not start";
    }
    kpi_IOUSBDeviceController_readyForHost(g.object);
    return nullptr;
}
} // namespace

void start() noexcept {
    static bool done;
    if (done || !bootdev::usb_c_device()) return;
    done = true;
    if (const char *why = bring_up()) klog("[pectin:usb-c] port left alone: %s\n", why);
}
} // namespace pectin::usb::port
