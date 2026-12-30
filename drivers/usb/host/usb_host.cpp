// The USB-C port as a USB host. Apple's IOUSBHostFamily finds the devices and starts their drivers, as on a Mac. This
// driver adds the controller and its port.

#include "usb_host.hpp"
#include "boot_device.hpp"
#include "dwc2_host.hpp"
#include "platform.hpp"
#include "port.hpp"
#include "usb_sleep.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"

inline void *operator new(size_t, void *memory) noexcept { return memory; }

namespace pectin::usb::host {
namespace {

struct IOWorkLoop;
struct IOEventSource;
struct IOFilterInterruptEventSource;
struct IOInterruptEventSource;
struct IOTimerEventSource;
struct AppleUSBHostController;
struct AppleUSBHostPort;
struct AppleUSBHostRequest;
struct IOUSBHostDevice;
struct IOUSBHostPipe;

// AppleUSBHostController::CreatePipeArgs
struct PipeArguments {
    const void *endpoint, *configuration;
    IOUSBHostDevice *device;
    void *interface;
};
// IOUSBHostPipe::StandardUSBDescriptors
struct PipeDescriptors {
    uint16_t version;
    uint8_t copy[6];
    const uint8_t *endpoint;
};
static_assert(offsetof(PipeDescriptors, endpoint) == 8);
// IOUSBHostIsochronousTransaction
struct __attribute__((packed)) Transaction {
    IOReturn status;
    uint32_t requested, offset, completed;
    uint64_t time;
    uint32_t options;
};
static_assert(sizeof(Transaction) == 28);

extern "C" {
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
void kpi_IOWorkLoop_closeGate(IOWorkLoop *);
void kpi_IOWorkLoop_openGate(IOWorkLoop *);
IOReturn kpi_IOWorkLoop_addEventSource(IOWorkLoop *, IOEventSource *);
IOFilterInterruptEventSource *kpi_IOFilterInterruptEventSource_create(
    OSObject *owner, void (*action)(OSObject *, IOFilterInterruptEventSource *, int),
    bool (*filter)(OSObject *, IOFilterInterruptEventSource *), IOService *provider, int index);
void kpi_IOFilterInterruptEventSource_signalInterrupt(IOFilterInterruptEventSource *);
void kpi_IOInterruptEventSource_enable(IOFilterInterruptEventSource *);
IOTimerEventSource *kpi_IOTimerEventSource_create(uint32_t, OSObject *, void (*)(OSObject *, IOTimerEventSource *));
IOReturn kpi_IOTimerEventSource_setTimeoutMS(IOTimerEventSource *, uint32_t);
void kpi_IOTimerEventSource_cancelTimeout(IOTimerEventSource *);
bool kpi_ml_set_interrupts_enabled(bool);
uint64_t kpi_mach_absolute_time();
void *kpi_memcpy(void *, const void *, size_t);
uint32_t kpi_OSBitAndAtomic(uint32_t, volatile uint32_t *);

extern const uint64_t kpi_vtable_AppleUSB20HostController[], kpi_vtable_AppleUSBHostPort[];
extern const OSMetaClass kpi_gMetaClass_AppleUSB20HostController, kpi_gMetaClass_AppleUSBHostPort;
void kpi_AppleUSB20HostController_ctor(void *, const OSMetaClass *);
bool kpi_AppleUSB20HostController_start(AppleUSBHostController *, IOService *);
IOReturn kpi_AppleUSB20HostController_closePipeGated(AppleUSBHostController *, IOUSBHostPipe *);
IOReturn kpi_AppleUSB20HostController_lowerOnePowerStateTo(AppleUSBHostController *, unsigned long);
IOReturn kpi_AppleUSBHostController_raiseOnePowerStateTo(AppleUSBHostController *, unsigned long);
bool kpi_AppleUSBHostController_init(AppleUSBHostController *, OSDictionary *);
bool kpi_AppleUSBHostController_attach(AppleUSBHostController *, IOService *);
void kpi_AppleUSBHostController_registerService(AppleUSBHostController *, IOOptionBits);

void kpi_AppleUSBHostPort_ctor(void *, const OSMetaClass *);
bool kpi_AppleUSBHostPort_init(AppleUSBHostPort *, OSDictionary *);
bool kpi_AppleUSBHostPort_start(AppleUSBHostPort *, IOService *);
void kpi_AppleUSBHostPort_registerService(AppleUSBHostPort *, IOOptionBits);
IOReturn kpi_AppleUSBHostPort_signalInterrupt(AppleUSBHostPort *, uint32_t);
void kpi_AppleUSBHostPort_setDeferredInterrupt(AppleUSBHostPort *, bool);
IOReturn kpi_AppleUSBHostPort_setPowerFloor(AppleUSBHostPort *, unsigned long);
IOReturn kpi_AppleUSBHostPort_remoteWake(AppleUSBHostPort *);
IOReturn kpi_AppleUSBHostPort_reset(AppleUSBHostPort *, uint32_t reason);
void kpi_AppleUSBHostPort_disconnect(AppleUSBHostPort *, uint32_t reason);
void kpi_AppleUSBHostPort_interruptOccurred(AppleUSBHostPort *, IOInterruptEventSource *, int);
IOReturn kpi_AppleUSBHostPort_acquireAddressLock(AppleUSBHostPort *);
void kpi_AppleUSBHostPort_releaseAddressLock(AppleUSBHostPort *);
IOUSBHostDevice *kpi_AppleUSBHostPort_createDevice(AppleUSBHostPort *, uint32_t options);
uint32_t kpi_AppleUSBHostPort_getPortType(AppleUSBHostPort *);

IOReturn kpi_AppleUSBRequestCompleter_completeRequestChain(AppleUSBHostRequest *);
uint16_t kpi_IOUSBHostDevice_getAddress(const IOUSBHostDevice *);
uint8_t kpi_IOUSBHostDevice_getSpeed(const IOUSBHostDevice *);
IOUSBHostPipe *kpi_IOUSBHostPipe_withDescriptorsAndOwners(
    const void *endpoint, const void *configuration, AppleUSBHostController *, IOUSBHostDevice *, void *interface,
    uint8_t speed, uint16_t address);
const uint8_t *kpi_IOUSBHostPipe_getEndpointDescriptor(IOUSBHostPipe *, uint32_t options);
}

constexpr const char *kFamily = "com.apple.iokit.IOUSBHostFamily";
constexpr const char *kController = "PectinUSBHostController", *kPort = "PectinUSBHostPort";
constexpr uint32_t kControllerBytes = 0xe08, kPortBytes = 0x3f8;
constexpr uint32_t kFirmwareUsb = 3;
constexpr uint32_t kBusNumber = 0x50; // away from the others, so that theirs stay the same

// Fields of AppleUSBHostPort
constexpr uint32_t kRecoveryMs = 0xa4, kEvents = 0xb8, kFailures = 0xbc, kDevice = 0x2e8, kConnections = 0x2fc,
                   kUnknownOnConnect = 0x310;
constexpr uint32_t kPowerLost = 1u << 1; // in kEvents
constexpr uint32_t kReasonConnection = 5, kReasonPowerLost = 6;
constexpr unsigned long kPowerSuspended = 2, kPowerOn = 3;

// AppleUSBHostPort's status
constexpr uint32_t kStatusFull = 0x100, kStatusLow = 0x200, kStatusHigh = 0x300, kStatusEnabled = 0x1000,
                   kStatusSuspended = 0x2000;

constexpr IOReturn error(uint32_t code) noexcept { return static_cast<IOReturn>(code); }
constexpr IOReturn kTimeout = error(0xe00002d6), kNoPower = error(0xe00002e3), kOverrun = error(0xe00002e8),
                   kTooLate = error(0xe00002ee), kNotResponding = error(0xe00002ed), kNoBandwidth = error(0xe00002ec), kStalled = error(0xe000404f);

template<class Result, class... Arguments>
Result call(const void *object, uint32_t slot, Arguments... arguments) noexcept {
    const auto *methods = *static_cast<const uint64_t *const *>(object);
    return reinterpret_cast<Result (*)(const void *, Arguments...)>(methods[slot])(object, arguments...);
}

struct Bus : MmioRegion {
    IOSimpleLock *guard;
    bool interrupts;
    void barrier() const noexcept { platform::dsb_sy(); }
    void delay(unsigned us) const noexcept { kpi_IODelay(us); }
    void sleep(unsigned ms) const noexcept { kpi_IOSleep(ms); }
    uint64_t now() const noexcept { return now_usec(); }
    uint64_t stamp() const noexcept { return kpi_mach_absolute_time(); }
    void copy(uint8_t *to, const uint8_t *from, uint32_t length) const noexcept { kpi_memcpy(to, from, length); }
    void lock() noexcept {
        const bool before = kpi_ml_set_interrupts_enabled(false);
        kpi_IOSimpleLockLock(guard);
        interrupts = before;
    }
    void unlock() noexcept {
        const bool before = interrupts;
        kpi_IOSimpleLockUnlock(guard);
        kpi_ml_set_interrupts_enabled(before);
    }
};

struct Request {
    Request *next;
    uint64_t length, actual;
    uint32_t timeout;
    bool in;
    uint8_t setup[8];
    AppleUSBHostRequest *apple;
    IOMemoryDescriptor *memory;
    // Isochronous only. The interrupt can't use the memory descriptor, so the buffer is mapped.
    uint64_t start;
    Transaction *transactions;
    IOMemoryMap *map;
    uint8_t *bytes;
    uint64_t size;
    uint32_t moved;
};

struct Client {
    struct Data {
        uint32_t offset, length;
    };
    Data transaction(const Request &, uint32_t index) noexcept;
    void transacted(Request &, uint32_t index, Result, uint32_t actual, uint64_t time) noexcept;
    void load(Request &, uint32_t offset, uint8_t *to, uint32_t length) noexcept;
    void store(Request &, uint32_t offset, const uint8_t *from, uint32_t length) noexcept;
    void finish(Request &, Result) noexcept;
};
using Core = Host<Bus, Client, Request>;

struct Pipe {
    Core::Pipe core;
    Pipe *next;
    IOUSBHostPipe *apple;
    platform::UncachedDmaRegion memory;
};

// The high speed hub that translates for a low or full speed device, and the port there
struct Route {
    uint8_t hub, port;
};

struct State {
    Bus bus;
    alignas(Core) uint8_t core[sizeof(Core)];
    IOWorkLoop *loop;
    IOFilterInterruptEventSource *source;
    IOTimerEventSource *timer;
    CustomMetaClass controller_type, port_type;
    uint64_t *controller_methods, *port_methods;
    AppleUSBHostController *controller;
    AppleUSBHostPort *port;
    Route route[128]; // by device address
    Pipe *pipes;
    Request *spare;
    IOReturn abort_status;
    bool port_pending;
};
constinit State g{};
constinit Client client{};

Core &core() noexcept { return *reinterpret_cast<Core *>(g.core); }
template<class T> T &field(void *object, uint32_t offset) noexcept {
    return *reinterpret_cast<T *>(static_cast<uint8_t *>(object) + offset);
}

// The core's thread side runs on the controller's work loop. The port has a work loop of its own.
struct Gate {
    Gate() noexcept { kpi_IOWorkLoop_closeGate(g.loop); }
    ~Gate() { kpi_IOWorkLoop_openGate(g.loop); }
    Gate(const Gate &) = delete;
    Gate &operator=(const Gate &) = delete;
};

// Requests. Their buffers can be of any memory descriptor class, hence the virtual prepare and complete.

// A sound buffer can be a ring, so a transaction may go on at its start.
template<class Copy>
void around(const Request &r, uint32_t offset, uint32_t length, Copy copy) noexcept {
    const uint64_t at = offset % r.size, first = r.size - at < length ? r.size - at : length;
    copy(r.bytes + at, 0, first);
    if (first < length) copy(r.bytes, first, length - first);
}
void Client::load(Request &r, uint32_t offset, uint8_t *to, uint32_t length) noexcept {
    if (!length) return;
    if (r.transactions) around(r, offset, length, [&](auto *p, auto at, auto n) { kpi_memcpy(to + at, p, n); });
    else kpi_IOMemoryDescriptor_readBytes(r.memory, offset, to, length);
}
void Client::store(Request &r, uint32_t offset, const uint8_t *from, uint32_t length) noexcept {
    if (r.transactions) around(r, offset, length, [&](auto *p, auto at, auto n) { kpi_memcpy(p, from + at, n); });
    else kpi_IOMemoryDescriptor_writeBytes(r.memory, offset, from, length);
}
IOReturn status_of(Result result) noexcept {
    switch (result) {
    case Result::done: return kIOReturnSuccess;
    case Result::stalled: return kStalled;
    case Result::no_response: return kNotResponding;
    case Result::overrun: return kOverrun;
    case Result::timeout: return kTimeout;
    case Result::late: return kTooLate;
    case Result::aborted: return g.abort_status;
    case Result::bus_error: break;
    }
    return kIOReturnError;
}
Client::Data Client::transaction(const Request &r, uint32_t index) noexcept {
    const auto &t = r.transactions[index];
    return {t.offset, t.requested};
}
// macOS keeps a second list for clients of its older interface. update copies one transaction there, and has to be
// called once for each of them.
void Client::transacted(Request &r, uint32_t index, Result result, uint32_t actual, uint64_t time) noexcept {
    auto &t = r.transactions[index];
    t.completed = actual;
    t.time = time;
    t.status = status_of(result);
    r.moved += actual;
    call<IOReturn>(r.apple, kpi::kSlotUsbReqUpdate);
}
void release_memory(Request &r) noexcept {
    if (r.map) kpi_OSObject_release(reinterpret_cast<const OSObject *>(r.map));
    if (r.memory) call<IOReturn>(r.memory, kpi::kSlotMdComplete, uint32_t(0));
    r.map = nullptr;
    r.memory = nullptr;
}
void Client::finish(Request &r, Result result) noexcept {
    if (r.transactions)
        while (r.actual < r.length)
            transacted(r, static_cast<uint32_t>(r.actual++), result, 0, kpi_mach_absolute_time());
    release_memory(r);
    auto *apple = r.apple;
    call<void>(apple, kpi::kSlotUsbReqSetStatus, status_of(result));
    call<void>(apple, kpi::kSlotUsbReqSetBytesTransferred, r.transactions ? r.moved : static_cast<uint32_t>(r.actual));
    call<void>(apple, kpi::kSlotUsbReqSetTimeStamp, kpi_mach_absolute_time());
    r.next = g.spare;
    g.spare = &r;
    kpi_AppleUSBRequestCompleter_completeRequestChain(apple);
}

// On the work loop: after an interrupt that asked for it, when the timer fires and after every call from Apple.
void work() noexcept {
    const uint32_t milliseconds = core().work();
    if (milliseconds) kpi_IOTimerEventSource_setTimeoutMS(g.timer, milliseconds);
    else kpi_IOTimerEventSource_cancelTimeout(g.timer);
    if (g.port && (core().changed() || core().waking())) kpi_AppleUSBHostPort_signalInterrupt(g.port, 0);
}
// macOS turns the interrupt off until the thread ran if this returns true. The bus can't wait that long.
// Sleep. macOS suspends the devices and leaves the controller on, and one that wants to go on ends the sleep, as does
// plugging one in. The other USB ports stay in use while the Pi sleeps (usb_sleep.hpp). That wouldn't work here: this
// controller interrupts each time a keyboard has nothing to say.
bool falling_asleep;
IOReturn system_power(void *, void *, uint32_t type, IOService *, void *, unsigned long) noexcept {
    const bool sleeps = type == power::will_sleep;
    if (!sleeps && type != power::will_not_sleep && type != power::will_wake) return kIOReturnSuccess;
    if (sleeps) apple_usb::ends_next_sleep(0, false);
    __atomic_store_n(&falling_asleep, sleeps, __ATOMIC_RELEASE);
    if (type == power::will_wake && apple_usb::ended_sleep(port::interrupt))
        klog("[pectin:usb-c] a device ended the sleep\n");
    return kIOReturnSuccess;
}

bool interrupt_filter(OSObject *, IOFilterInterruptEventSource *source) noexcept {
    if (!core().interrupt()) return false;
    // macOS takes this interrupt, but no longer stops for it.
    if (__atomic_load_n(&falling_asleep, __ATOMIC_ACQUIRE) && core().waking())
        apple_usb::ends_next_sleep(port::interrupt, true);
    kpi_IOFilterInterruptEventSource_signalInterrupt(source);
    return false;
}
void interrupt_action(OSObject *, IOFilterInterruptEventSource *, int) noexcept { work(); }
void timer_action(OSObject *, IOTimerEventSource *) noexcept { work(); }

// Pipes

Speed core_speed(uint32_t speed) noexcept { return speed == 2 ? Speed::high : speed == 1 ? Speed::full : Speed::low; }

// USB 2.0, 9.6.6
Target target(const uint8_t *endpoint, uint32_t speed, uint16_t address) noexcept {
    const uint32_t size = endpoint[4] | endpoint[5] << 8;
    Target t{};
    t.address = static_cast<uint8_t>(address);
    t.number = endpoint[2] & 15;
    t.in = endpoint[2] & 0x80;
    t.type = static_cast<dwc2::Type>(endpoint[3] & 3);
    t.speed = core_speed(speed);
    t.packet = size & 0x7ff;
    t.burst = 1;
    if (t.speed != Speed::high && address < 128) {
        t.hub = g.route[address].hub;
        t.hub_port = g.route[address].port;
    }
    if (!t.periodic()) return t;
    const uint32_t every = endpoint[6] ? endpoint[6] : 1;
    const uint32_t power = 1u << ((every > 16 ? 16 : every) - 1);
    if (t.speed == Speed::high) {
        t.burst = static_cast<uint8_t>(((size >> 11) & 3) + 1);
        t.interval = power;
    } else {
        t.interval = (t.type == dwc2::Type::isochronous ? power : every) * 8;
    }
    return t;
}

Pipe *find(const IOUSBHostPipe *apple) noexcept {
    for (auto *p = g.pipes; p; p = p->next)
        if (p->apple == apple) return p;
    return nullptr;
}
const uint8_t *descriptor(IOUSBHostPipe *pipe) noexcept { return kpi_IOUSBHostPipe_getEndpointDescriptor(pipe, 1); }

IOReturn open_pipe(const PipeArguments &a, uint32_t speed, uint16_t address, IOUSBHostPipe *&result) noexcept {
    result = nullptr;
    auto *apple = kpi_IOUSBHostPipe_withDescriptorsAndOwners(a.endpoint, a.configuration, g.controller, a.device,
                                                             a.interface, static_cast<uint8_t>(speed), address);
    if (!apple) return kIOReturnNoMemory;
    const auto where = target(descriptor(apple), speed, address);
    auto *p = static_cast<Pipe *>(kpi_IOMallocData(sizeof(Pipe)));
    IOReturn why = kIOReturnNoMemory;
    if (p) {
        new (p) Pipe{};
        if (!where.valid()) why = kIOReturnBadArgument;
        else if (p->memory.alloc(where.memory_bytes(), 4096, 0xffffffff)) {
            if (core().open(p->core, where, {p->memory.as<uint8_t>(), static_cast<uint32_t>(p->memory.phys)})) {
                p->apple = result = apple;
                p->next = g.pipes;
                g.pipes = p;
                return kIOReturnSuccess;
            }
            why = kNoBandwidth;
        }
        p->memory.release();
        kpi_IOFreeData(p, sizeof(Pipe));
    }
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(apple));
    return why;
}

// PectinUSBHostController: what AppleUSB20HostController leaves to the hardware. Apple calls the methods whose names
// end in Gated on the work loop.

OSObject *no_factory(const OSMetaClass *) noexcept { return nullptr; }
void keep(void *) noexcept {}
IOReturn unsupported(void *) noexcept { return kIOReturnUnsupported; } // streams are for USB 3
const OSMetaClass *controller_class(const void *) noexcept { return g.controller_type.as_meta(); }
const OSMetaClass *port_class(const void *) noexcept { return g.port_type.as_meta(); }

IOReturn create_pipe(void *, PipeArguments *a, IOUSBHostPipe *&result) noexcept {
    if (!a || !a->device) return kIOReturnBadArgument;
    return open_pipe(*a, kpi_IOUSBHostDevice_getSpeed(a->device), kpi_IOUSBHostDevice_getAddress(a->device), result);
}
// The pipe to address 0, where a device waits for its own address
IOReturn create_address_pipe(void *, const void *endpoint, uint8_t speed, IOUSBHostPipe *&result) noexcept {
    return open_pipe({endpoint, nullptr, nullptr, nullptr}, speed, 0, result);
}
IOReturn close_pipe(AppleUSBHostController *self, IOUSBHostPipe *apple) noexcept {
    for (auto **link = &g.pipes; auto *p = *link; link = &p->next) {
        if (p->apple != apple) continue;
        *link = p->next;
        g.abort_status = kIOReturnAborted;
        core().close(p->core);
        p->memory.release();
        kpi_IOFreeData(p, sizeof(Pipe));
        break;
    }
    return kpi_AppleUSB20HostController_closePipeGated(self, apple);
}
IOReturn adjust_pipe(void *, IOUSBHostPipe *apple, PipeDescriptors &descriptors) noexcept {
    auto *p = find(apple);
    if (!p || !descriptors.endpoint) return kIOReturnBadArgument;
    const auto &now = p->core.where();
    const uint32_t speed = now.speed == Speed::high ? 2 : now.speed == Speed::full ? 1 : 0;
    const auto next = target(descriptors.endpoint, speed, now.address);
    // The endpoint keeps its memory, and an isochronous one its place in time.
    if (!next.valid() || next.capacity() > now.capacity() || next.memory_bytes() > now.memory_bytes() ||
        (now.type == dwc2::Type::isochronous && next.interval != now.interval))
        return kIOReturnBadArgument;
    core().adjust(p->core, next);
    work();
    return kIOReturnSuccess;
}

IOReturn submit(void *, AppleUSBHostRequest *apple) noexcept {
    auto *p = find(call<IOUSBHostPipe *>(apple, kpi::kSlotUsbReqGetPipe));
    if (!p) return kIOReturnBadArgument;
    const bool timed = p->core.where().type == dwc2::Type::isochronous;
    auto *memory = call<IOMemoryDescriptor *>(apple, kpi::kSlotUsbReqGetBuffer);
    uint32_t length = call<uint32_t>(apple, timed ? kpi::kSlotUsbReqGetNumTransactions : kpi::kSlotUsbReqGetIOLength);
    auto *transactions = timed ? call<Transaction *>(apple, kpi::kSlotUsbReqGetTransactions) : nullptr;
    if (timed && (!length || !transactions || !memory)) return kIOReturnBadArgument;
    const uint8_t *setup = nullptr;
    if (p->core.where().type == dwc2::Type::control) {
        setup = call<const uint8_t *>(apple, kpi::kSlotUsbReqGetRequest);
        if (!setup) return kIOReturnBadArgument;
        const uint32_t wanted = setup[6] | setup[7] << 8;
        if (wanted > length) return kIOReturnBadArgument;
        length = wanted;
    }
    if (length && !memory) return kIOReturnBadArgument;

    auto *r = g.spare;
    if (r) g.spare = r->next;
    else r = static_cast<Request *>(kpi_IOMallocData(sizeof(Request)));
    if (!r) return kIOReturnNoMemory;
    *r = {};
    r->apple = apple;
    r->length = length;
    r->memory = length ? memory : nullptr;
    r->timeout = call<uint32_t>(apple, kpi::kSlotUsbReqGetTimeout);
    if (setup) {
        for (unsigned i = 0; i < 8; ++i) r->setup[i] = setup[i];
        r->in = setup[0] & 0x80;
    }
    IOReturn why = r->memory ? call<IOReturn>(r->memory, kpi::kSlotMdPrepare, uint32_t(0)) : kIOReturnSuccess;
    if (why) r->memory = nullptr;
    if (!why && timed) {
        r->transactions = transactions;
        constexpr IOOptionBits read_only = 0x1000; // kIOMapReadOnly
        r->map = kpi_IOMemoryDescriptor_map(memory, p->core.where().in ? 0 : read_only);
        r->bytes = r->map ? reinterpret_cast<uint8_t *>(kpi_IOMemoryMap_getVirtualAddress(r->map)) : nullptr;
        r->size = kpi_IOMemoryDescriptor_getLength(memory);
        if (!r->bytes || !r->size) why = kIOReturnNoMemory;
        for (uint32_t i = 0; i < length && !why; ++i)
            if (transactions[i].requested > r->size) why = kIOReturnBadArgument;
    }
    if (!why) {
        const auto first = timed ? call<uint64_t>(apple, kpi::kSlotUsbReqGetStartFrame) : 0;
        const auto result = timed                           ? core().submit(p->core, *r, first)
                            : core().submit(p->core, *r) ? Result::done
                                                            : Result::no_response;
        if (result == Result::done) {
            work();
            return kIOReturnSuccess;
        }
        why = status_of(result);
    }
    release_memory(*r);
    r->next = g.spare;
    g.spare = r;
    return why;
}
IOReturn abort_pipe(void *, IOUSBHostPipe *apple, IOReturn status, IOService *owner) noexcept {
    auto *p = find(apple);
    if (!p) return kIOReturnBadArgument;
    g.abort_status = status;
    core().abort(p->core, Result::aborted, [owner](const Request &r) {
        return !owner || call<IOService *>(r.apple, kpi::kSlotUsbReqGetClient) == owner;
    });
    work();
    return kIOReturnSuccess;
}
IOReturn clear_stall(void *, IOUSBHostPipe *apple) noexcept {
    auto *p = find(apple);
    if (!p) return kIOReturnBadArgument;
    g.abort_status = kIOReturnAborted;
    core().clear_halt(p->core);
    work();
    return kIOReturnSuccess;
}
IOReturn pause_pipes(IOUSBHostDevice *device, bool on) noexcept {
    const uint16_t address = kpi_IOUSBHostDevice_getAddress(device);
    IOReturn result = kIOReturnNotFound;
    for (auto *p = g.pipes; p; p = p->next) {
        if (p->core.where().address != address) continue;
        core().pause(p->core, on);
        result = kIOReturnSuccess;
    }
    work();
    return result;
}
IOReturn suspend_pipes(void *, IOUSBHostDevice *device) noexcept { return pause_pipes(device, true); }
IOReturn resume_pipes(void *, IOUSBHostDevice *device) noexcept { return pause_pipes(device, false); }

// macOS says where a device is before it opens its pipes, first for address 0. Below a hub of full speed, the high
// speed hub further up does the translating.
IOReturn set_route(void *, uint16_t address, uint32_t speed, uint16_t hub, uint32_t port) noexcept {
    if (address > 127 || hub > 127 || port > 127) return kIOReturnBadArgument;
    Route route{};
    if (speed != 2 && hub) {
        route = g.route[hub];
        if (!route.hub) route = {static_cast<uint8_t>(hub), static_cast<uint8_t>(port)};
    }
    g.route[address] = route;
    return kIOReturnSuccess;
}

// An address stays taken as long as it has pipes.
bool address_in_use(void *, uint16_t address) noexcept {
    for (auto *p = g.pipes; p; p = p->next)
        if (p->core.where().address == address) return true;
    return false;
}

void *dma_command(void *, uint32_t, uint32_t) noexcept { return nullptr; } // the data goes through the pipe's memory
bool filter_occurred(void *, IOFilterInterruptEventSource *) noexcept { return false; }
void interrupt_occurred(void *, IOInterruptEventSource *, int) noexcept {}

uint64_t microframes(void *) noexcept { return core().microframes(); }
uint64_t make_microframe(const void *, uint64_t, uint64_t raw) noexcept { return raw; } // it never wraps
uint64_t reference_microframe(void *, uint64_t &time) noexcept {
    uint32_t since;
    const uint64_t number = core().microframes(&since);
    uint64_t passed = 0;
    kpi_nanoseconds_to_absolutetime(uint64_t(since) * 1000, &passed);
    time = kpi_mach_absolute_time() - passed;
    return number;
}

IOReturn raise_power(AppleUSBHostController *self, unsigned long state) noexcept {
    const IOReturn result = kpi_AppleUSBHostController_raiseOnePowerStateTo(self, state);
    if (result || state != 1) return result;
    if (core().start()) return kIOReturnSuccess;
    klog("[pectin:usb-c] the controller did not start as a host\n");
    return kIOReturnNotReady;
}
IOReturn lower_power(AppleUSBHostController *self, unsigned long state) noexcept {
    const IOReturn result = kpi_AppleUSB20HostController_lowerOnePowerStateTo(self, state);
    if (!state) {
        core().stop();
        kpi_IOTimerEventSource_cancelTimeout(g.timer);
    }
    return result;
}

void put(OSDictionary *properties, const char *key, OSObject *value) noexcept {
    if (!value) return;
    kpi_OSDictionary_setObject(properties, key, value);
    kpi_OSObject_release(value);
}

IOReturn create_ports(AppleUSBHostController *self) noexcept {
    if (g.port) return kIOReturnSuccess;
    auto *port = static_cast<AppleUSBHostPort *>(kpi_IOMallocData(kPortBytes));
    auto *properties = kpi_OSDictionary_withCapacity(2);
    if (!port || !properties) return kIOReturnNoMemory;
    mem_zero(port, kPortBytes);
    kpi_AppleUSBHostPort_ctor(port, g.port_type.as_meta());
    install_vptr(port, g.port_methods);
    kpi_OSMetaClass_instanceConstructed(g.port_type.as_meta());
    const uint32_t number = 1;
    put(properties, "usb-port-number", reinterpret_cast<OSObject *>(kpi_OSData_withBytes(&number, sizeof number)));
    put(properties, "UsbConnector", kpi_OSNumber_withNumber(9, 32)); // kUSBHostConnectorTypeUSBTypeC
    auto *service = reinterpret_cast<IOService *>(port), *provider = reinterpret_cast<IOService *>(self);
    const bool ready = kpi_AppleUSBHostPort_init(port, properties) && kpi_IOService_attach(service, provider) &&
                       kpi_AppleUSBHostPort_start(port, provider);
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(properties));
    if (!ready) {
        klog("[pectin:usb-c] the port did not start\n");
        return kIOReturnError;
    }
    kpi_IORegistryEntry_setName(port, kPort, nullptr);
    kpi_AppleUSBHostPort_registerService(port, 0);
    g.port = port;
    g.port_pending = true; // a device that was there before
    kpi_AppleUSBHostPort_signalInterrupt(port, 0);
    return kIOReturnSuccess;
}

// PectinUSBHostPort: what AppleUSBHostPort leaves to the hardware

IOReturn port_power(void *) noexcept { return kIOReturnSuccess; } // on as long as the controller is
IOReturn port_suspend(void *) noexcept {
    Gate gate;
    core().suspend();
    return kIOReturnSuccess;
}
IOReturn port_resume(void *) noexcept {
    Gate gate;
    const bool awake = core().resume();
    work();
    return awake ? kIOReturnSuccess : kNotResponding;
}
IOReturn port_status(AppleUSBHostPort *self, uint32_t &status) noexcept {
    const auto port = core().port();
    status = kpi_AppleUSBHostPort_getPortType(self);
    // The speed isn't known before the first reset.
    if (port.connected)
        status |= !port.enabled || port.speed == Speed::full ? kStatusFull
                  : port.speed == Speed::low                 ? kStatusLow
                                                             : kStatusHigh;
    if (port.enabled) status |= kStatusEnabled;
    if (port.suspended) status |= kStatusSuspended;
    return kIOReturnSuccess;
}
uint32_t port_speed(void *) noexcept {
    const auto port = core().port();
    return !port.enabled ? 8 : port.speed == Speed::high ? 2 : port.speed == Speed::full ? 1 : 0; // 8: none
}

IOUSBHostDevice *port_reset(AppleUSBHostPort *self, uint32_t milliseconds) noexcept {
    kpi_AppleUSBHostPort_acquireAddressLock(self);
    bool ready;
    {
        Gate gate;
        ready = core().reset(milliseconds);
        work();
    }
    IOUSBHostDevice *device = nullptr;
    if (ready) {
        kpi_IOSleep(field<uint32_t>(self, kRecoveryMs) * (field<uint32_t>(self, kFailures) + 1)); // as in Apple's
        device = kpi_AppleUSBHostPort_createDevice(self, 0);
        if (!device) {
            Gate gate;
            core().disable();
        }
    }
    kpi_AppleUSBHostPort_releaseAddressLock(self);
    return device;
}

// USB 2.0, 7.1.7.3: a connection counts once nothing changed for 100 ms.
void wait_for_plug() noexcept {
    for (unsigned waited = 0, steady = 0; steady < 100 && waited < 1000; waited += 10) {
        kpi_IOSleep(10);
        steady = core().take_change() ? 0 : steady + 10;
    }
}
void port_interrupt(AppleUSBHostPort *self, IOInterruptEventSource *source, int count) noexcept {
    const bool occupied = field<void *>(self, kDevice);
    if (kpi_AppleUSBHostPort_setPowerFloor(self, occupied ? kPowerSuspended : kPowerOn)) {
        kpi_AppleUSBHostPort_setDeferredInterrupt(self, true);
        return kpi_AppleUSBHostPort_interruptOccurred(self, source, count);
    }
    const bool lost = kpi_OSBitAndAtomic(~0x32u, &field<uint32_t>(self, kEvents)) & kPowerLost;
    if (core().take_change()) g.port_pending = true;
    if (g.port_pending || lost) {
        g.port_pending = false;
        wait_for_plug();
        const uint32_t reason = lost ? kReasonPowerLost : kReasonConnection;
        if (!core().port().connected) {
            kpi_AppleUSBHostPort_disconnect(self, reason);
        } else {
            field<uint32_t>(self, kUnknownOnConnect) = 0;
            ++field<uint32_t>(self, kConnections);
            if (kpi_AppleUSBHostPort_reset(self, reason) == kNoPower) {
                g.port_pending = true;
                kpi_AppleUSBHostPort_setDeferredInterrupt(self, true);
            }
        }
    }
    if (core().take_wake() && field<void *>(self, kDevice)) kpi_AppleUSBHostPort_remoteWake(self);
    kpi_AppleUSBHostPort_setPowerFloor(self, 0);
    kpi_AppleUSBHostPort_interruptOccurred(self, source, count);
}

bool make_classes() noexcept {
    const auto *controller = &kpi_gMetaClass_AppleUSB20HostController, *port = &kpi_gMetaClass_AppleUSBHostPort;
    if (kpi_OSKextLoadKextWithIdentifier(kFamily) || kpi_OSMetaClass_getClassSize(controller) != kControllerBytes ||
        kpi_OSMetaClass_getClassSize(port) != kPortBytes)
        return false;
    void *module = kpi_OSMetaClass_preModLoad(kFamily);
    if (!module) return false;
    const bool named = g.controller_type.init(kController, controller, kControllerBytes, no_factory) &&
                       g.port_type.init(kPort, port, kPortBytes, no_factory);
    if (kpi_OSMetaClass_postModLoad(module) || !named) return false;

    auto *c = clone_vtable(kpi_vtable_AppleUSB20HostController, kpi::kVtableSlotsAppleUSB20HostController);
    auto *p = clone_vtable(kpi_vtable_AppleUSBHostPort, kpi::kVtableSlotsAppleUSBHostPort);
    if (!c || !p) return false;
    g.controller_methods = c;
    g.port_methods = p;
    set_vslot(c, kpi::kSlotDtorD1, keep);
    set_vslot(c, kpi::kSlotDtorD0, keep);
    set_vslot(c, kpi::kSlotGetMetaClass, controller_class);
    set_vslot(c, kpi::kSlotUsbHcLowerPower, lower_power);
    set_vslot(c, kpi::kSlotUsbHcRaisePower, raise_power);
    set_vslot(c, kpi::kSlotUsbHcCreatePipeGated, create_pipe);
    set_vslot(c, kpi::kSlotUsbHcIoGated, submit);
    set_vslot(c, kpi::kSlotUsbHcAbortPipeGated, abort_pipe);
    set_vslot(c, kpi::kSlotUsbHcClearPipeStallGated, clear_stall);
    set_vslot(c, kpi::kSlotUsbHcSuspendPipesGated, suspend_pipes);
    set_vslot(c, kpi::kSlotUsbHcResumePipesGated, resume_pipes);
    set_vslot(c, kpi::kSlotUsbHcAdjustPipeGated, adjust_pipe);
    set_vslot(c, kpi::kSlotUsbHcClosePipeGated, close_pipe);
    set_vslot(c, kpi::kSlotUsbHcEnableStreamsGated, unsupported);
    set_vslot(c, kpi::kSlotUsbHcDisableStreamsGated, unsupported);
    set_vslot(c, kpi::kSlotUsbHcCreateStreamGated, unsupported);
    set_vslot(c, kpi::kSlotUsbHcAbortStreamGated, unsupported);
    set_vslot(c, kpi::kSlotUsbHcCloseStreamGated, unsupported);
    set_vslot(c, kpi::kSlotUsbHcGetDMACommand, dma_command);
    set_vslot(c, kpi::kSlotUsbHcCreatePorts, create_ports);
    set_vslot(c, kpi::kSlotUsbHcFilterOccurred, filter_occurred);
    set_vslot(c, kpi::kSlotUsbHcInterruptOccurred, interrupt_occurred);
    set_vslot(c, kpi::kSlotUsbHcGetRawMicroFrameCount, microframes);
    set_vslot(c, kpi::kSlotUsbHcMakeMicroframeNumber, make_microframe);
    set_vslot(c, kpi::kSlotUsbHcGenerateRawRefMicroframe, reference_microframe);
    set_vslot(c, kpi::kSlotUsbHc20SetRoute, set_route);
    set_vslot(c, kpi::kSlotUsbHc20CreateAddressPipe, create_address_pipe);
    set_vslot(c, kpi::kSlotUsbHc20AddressInUse, address_in_use);

    set_vslot(p, kpi::kSlotDtorD1, keep);
    set_vslot(p, kpi::kSlotDtorD0, keep);
    set_vslot(p, kpi::kSlotGetMetaClass, port_class);
    set_vslot(p, kpi::kSlotUsbPortPowerOff, port_power);
    set_vslot(p, kpi::kSlotUsbPortPowerOn, port_power);
    set_vslot(p, kpi::kSlotUsbPortSuspend, port_suspend);
    set_vslot(p, kpi::kSlotUsbPortResume, port_resume);
    set_vslot(p, kpi::kSlotUsbPortResetAndCreateDevice, port_reset);
    set_vslot(p, kpi::kSlotUsbPortInterruptOccurred, port_interrupt);
    set_vslot(p, kpi::kSlotUsbPortGetPortStatusGated, port_status);
    set_vslot(p, kpi::kSlotUsbPortGetPortSpeed, port_speed);
    return true;
}

bool route_interrupt() noexcept { return apple_usb::sleep_call(0x77770008, port::interrupt) == 0; }

const char *bring_up() noexcept {
    if (!mbox::power_on(kFirmwareUsb)) return "the firmware did not accept the power request";
    if (!g.bus.map(port::base, port::bytes)) return "could not map its registers";
    g.bus.guard = kpi_IOSimpleLockAlloc();
    if (!g.bus.guard) return "no memory";
    const auto hardware = probe(g.bus);
    if (!hardware.usable) {
        klog("[pectin:usb-c] unexpected controller %08x\n", hardware.id);
        return "unknown controller";
    }
    new (g.core) Core(g.bus, client, hardware);
    if (!make_classes()) return "IOUSBHostFamily did not accept the driver";

    auto *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/usb-c");
    auto *provider = entry ? static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService")) : nullptr;
    auto *controller = provider ? kpi_IOMallocData(kControllerBytes) : nullptr;
    if (!controller) return "could not create the service";
    mem_zero(controller, kControllerBytes);
    kpi_AppleUSB20HostController_ctor(controller, g.controller_type.as_meta());
    install_vptr(controller, g.controller_methods);
    kpi_OSMetaClass_instanceConstructed(g.controller_type.as_meta());
    g.controller = static_cast<AppleUSBHostController *>(controller);
    kpi_IORegistryEntry_setPropU64(provider, "USBBusNumber", kBusNumber, 32);
    if (!kpi_AppleUSBHostController_init(g.controller, nullptr) ||
        !kpi_AppleUSBHostController_attach(g.controller, provider) ||
        !kpi_AppleUSB20HostController_start(g.controller, provider))
        return "the service did not start";
    kpi_IORegistryEntry_setName(controller, kController, nullptr);
    kpi_IORegistryEntry_setPropStr(controller, "IOClass", kController);

    // Without a power state the controller stays off, so nothing happens before registerService.
    auto *owner = static_cast<OSObject *>(controller);
    g.loop = call<IOWorkLoop *>(controller, kpi::kSlotGetWorkLoop);
    g.source = kpi_IOFilterInterruptEventSource_create(owner, interrupt_action, interrupt_filter, provider, 0);
    g.timer = kpi_IOTimerEventSource_create(0xff, owner, timer_action); // kIOTimerEventSourceOptionsPriorityWorkLoop
    if (!g.source || !g.timer || kpi_IOWorkLoop_addEventSource(g.loop, reinterpret_cast<IOEventSource *>(g.source)) ||
        kpi_IOWorkLoop_addEventSource(g.loop, reinterpret_cast<IOEventSource *>(g.timer)) || !route_interrupt())
        return "could not route its interrupt";
    kpi_IOInterruptEventSource_enable(g.source);
    if (!kpi_registerPrioritySleepWakeInterest(system_power, nullptr, nullptr) ||
        !apple_usb::ends_sleep(port::interrupt))
        klog("[pectin:usb-c] devices can't end the sleep\n");
    kpi_AppleUSBHostController_registerService(g.controller, 0);
    klog("[pectin:usb-c] DWC2 %08x as a host with %u channels\n", hardware.id, hardware.channels);
    return nullptr;
}
} // namespace

void start() noexcept {
    static bool done;
    if (done || !bootdev::usb_c_host()) return;
    done = true;
    if (const char *why = bring_up()) klog("[pectin:usb-c] port left alone: %s\n", why);
}
} // namespace pectin::usb::host
