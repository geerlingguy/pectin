#include "header.hpp"
#include "controller.hpp"
#include "requests.hpp"
#include "edges.hpp"
#include "transaction.hpp"
#include "ssi.hpp"
#include "boot_device.hpp"
#include "rp1.hpp"
#include "platform.hpp"
#include "uart_log.hpp"

namespace pectin::header {
extern "C" void kpi_IOService_detach(IOService *, IOService *);
extern "C" uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
Controller *board;

bool Interrupts::prepare(uint64_t base) {
    if (!rp1::msi::prepare(base)) return false;
    auto *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/rp1-msi");
    if (!entry) return false;
    nub = static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService"));
    if (!nub) kpi_OSObject_release(reinterpret_cast<OSObject *>(entry));
    return nub != nullptr;
}

bool Interrupts::route(unsigned vector, IOInterruptHandlerFn handler, void *argument) {
    if ((vector > 5 && vector != kI2cVector && vector != kSpiVector && vector != kShiftVector && vector-kWireVector >= wires::buses) || !nub || (enabled & bit(vector))) return false;
    auto *owner = reinterpret_cast<OSObject *>(nub);
    if (kpi_IOService_registerInterrupt(nub, vector, owner, handler, argument)) return false;
    if (kpi_IOService_enableInterrupt(nub, vector)) {
        kpi_IOService_unregisterInterrupt(nub, vector);
        return false;
    }
    if (!rp1::msi::route(source(vector), vector, rp1::msi::Trigger::level)) {
        kpi_IOService_disableInterrupt(nub, vector);
        kpi_IOService_unregisterInterrupt(nub, vector);
        return false;
    }
    enabled |= bit(vector);
    return true;
}

void prepare() noexcept { uartlog::init(); }
namespace {
struct Connection { Interface port; bool closed, localUser; };
Connection &connection(void *client) {
    auto *end=static_cast<uint8_t *>(client)+board->clientBytes;
    return *reinterpret_cast<Connection *>(end-sizeof(Connection));
}

void i2cInterrupt(OSObject *, void *, IOService *, int) {
    auto &b = *board;
    kpi_IOSimpleLockLock(b.edgeLock);
    b.wire.wr32(i2c::kDwIcIntrMask, 0);
    b.i2cIrq = true;
    b.irq.acknowledge(kI2cVector);
    kpi_thread_wakeup_prim(&b.i2cIrq, false, kThreadAwakened);
    kpi_IOSimpleLockUnlock(b.edgeLock);
}

void wireInterrupt(OSObject *, void *argument, IOService *, int) {
    auto &b = *board;
    const auto bus = static_cast<unsigned>(reinterpret_cast<uintptr_t>(argument));
    kpi_IOSimpleLockLock(b.edgeLock);
    b.wires.control[bus].wr32(i2c::kDwIcIntrMask, 0);
    b.wires.woken[bus] = true;
    b.irq.acknowledge(kWireVector + bus);
    kpi_thread_wakeup_prim(&b.wires.woken[bus], false, kThreadAwakened);
    kpi_IOSimpleLockUnlock(b.edgeLock);
}

void spiInterrupt(OSObject *, void *argument, IOService *, int) {
    auto &b = *board;
    const bool pins = argument;
    auto &woken = pins ? b.shifter.woken : b.spiIrq;
    kpi_IOSimpleLockLock(b.edgeLock);
    (pins ? b.shifter.control : b.ssi).wr32(0x2c, 0);
    woken = true;
    b.irq.acknowledge(pins ? kShiftVector : kSpiVector);
    kpi_thread_wakeup_prim(&woken, false, kThreadAwakened);
    kpi_IOSimpleLockUnlock(b.edgeLock);
}

void waitBusIrq(MmioRegion &reg, uint32_t maskOff, uint32_t rawOff, bool &flag,
                uint32_t mask, uint64_t remUs) {
    uint64_t nowAbs = 0, deltaAbs = 0;
    kpi_clock_get_uptime(&nowAbs);
    kpi_nanoseconds_to_absolutetime(remUs * 1000ull, &deltaAbs);
    int waitRes = 0;
    {
        EdgeGuard guard;
        flag = false;
        reg.wr32(maskOff, mask);
        if ((reg.rd32(rawOff) & mask) != 0u) {
            reg.wr32(maskOff, 0);
            return;
        }
        waitRes = kpi_assert_wait_deadline(&flag, 0, nowAbs + deltaAbs);
    }
    if (waitRes == kThreadWaiting) (void)kpi_thread_block(nullptr);
    EdgeGuard guard;
    reg.wr32(maskOff, 0);
}

IOReturn report(i2c::Result result, unsigned count, uint32_t hz, RP1Reply &out) {
    if (result==i2c::Result::noDevice) return kIOReturnNoDevice;
    if (result!=i2c::Result::success) return kIOReturnIOError;
    out.count=count;
    out.hz=hz;
    return kIOReturnSuccess;
}

// Turns two claimed inputs into an I2C bus and sends one transfer over it.
IOReturn transferOverPins(void *client, const RP1Request &r, RP1Reply &out) {
    auto &b=*board;
    const unsigned sda=r.sda, bus=wires::pair(sda).bus;
    if (b.claims.owner[sda]!=client || b.claims.owner[sda+1]!=client) return kIOReturnNotOpen;
    if (b.claims.outputs & wires::mask(sda)) return kIOReturnBadArgument;
    auto &control=b.wires.control[bus];
    if (!b.config.busClock) return kIOReturnOffline;
    if (!b.wires.mapped[bus]) {
        if (!control.map(rp1::base()+wires::offset(bus),0x1000)) return kIOReturnOffline;
        b.wires.mapped[bus]=true;
    }
    if (control.rd32(0xfc)!=0x44570140u) return kIOReturnOffline;
    if (!(b.wires.running() & bit(sda))) {
        // GPIO2 and 3 already use I2C1.
        if ((bus==1 && b.config.i2cHz) || !b.wires.join(sda)) return kIOReturnExclusiveAccess;
        for (unsigned i=sda;i<=sda+1;++i) {
            if (b.watched & bit(i)) watch(i,false);
            b.bank.mux(i,wires::function,RP1PullUp);
        }
        if (b.irq.enabled) b.irq.route(kWireVector+bus,wireInterrupt,reinterpret_cast<void *>(uintptr_t(bus)));
    }
    auto wait=[&b,&control,bus](uint32_t mask, uint64_t remUs){
        if (b.irq.enabled & (1u<<(kWireVector+bus)))
            waitBusIrq(control, i2c::kDwIcIntrMask, i2c::kDwIcRawIntrStat, b.wires.woken[bus], mask, remUs);
    };
    return report(i2c::transfer(control,now_usec,b.config.busClock,r.hz,r.target,r.bytes,r.writeCount,
                                out.bytes,r.readCount,wait),r.readCount,r.hz,out);
}

// Turns three claimed pins into SPI1 and sends one transfer to the device behind a fourth.
IOReturn shiftOverPins(void *client, const RP1Request &r, RP1Reply &out) {
    auto &b=*board;
    auto &bus=b.shifter;
    const unsigned chip=r.target;
    const uint32_t used=spipins::shared|bit(chip);
    for (unsigned i=0;i<pinCount;++i) if ((used&bit(i)) && b.claims.owner[i]!=client) return kIOReturnNotOpen;
    if ((b.claims.outputs&used)!=(spipins::driven|bit(chip)) || ((b.pulses.running()|b.outputs.running())&bit(chip))) return kIOReturnBadArgument;
    if (!b.config.busClock) return kIOReturnOffline;
    if (!bus.mapped) {
        if (!bus.control.map(rp1::base()+spipins::offset,0x1000)) return kIOReturnOffline;
        bus.mapped=true;
    }
    if (bus.control.rd32(8)) return kIOReturnOffline;
    if (!(bus.pins&bit(chip))) b.bank.set(chip,true);
    if (!(bus.pins&spipins::shared)) {
        for (unsigned i=spipins::dataIn;i<=spipins::clock;++i) {
            if (b.watched&bit(i)) watch(i,false);
            stopPulse(i);
            stopClock(i);
            if (spipins::driven&bit(i)) b.bank.strengthen(i);
            b.bank.select(i,spipins::function);
        }
        if (b.irq.enabled) b.irq.route(kShiftVector,spiInterrupt,&bus);
    }
    bus.pins|=used;
    auto select=[&b,chip](bool on){ b.bank.set(chip,!on); };
    auto wait=[&b,&bus](uint32_t mask, uint64_t remUs){
        if (b.irq.enabled & (1u<<kShiftVector)) waitBusIrq(bus.control, 0x2c, 0x34, bus.woken, mask, remUs);
    };
    if (!spi::exchange(bus.control,now_usec,select,b.config.busClock,r.hz,r.mode,0,r.bytes,out.bytes,r.writeCount,wait)) return kIOReturnIOError;
    out.hz=b.config.busClock/spi::divisor(b.config.busClock,r.hz);
    out.count=r.readCount;
    return kIOReturnSuccess;
}

IOReturn dispatch(void *client, unsigned op, const RP1Request &r, RP1Reply &out) {
    auto &b=*board;
    auto &c=b.config;
    auto &pins=b.bank;
    auto &claims=b.claims;
    const unsigned n=r.target;
    if (connection(client).closed) return kIOReturnNotOpen;
    out.version=RP1Version;
    if (op==RP1Inventory) {
        switch (connection(client).port) {
            case Interface::gpio:
                out.interrupts=b.irq.enabled&1;
                out.reserved=claims.reserved;
                out.claimed=claims.used;
                out.pulsing=b.pulses.running();
                out.clocking=b.outputs.running();
                out.wired=b.wires.running();
                out.shifting=b.shifter.pins;
                for (unsigned i=0;i<pinCount;++i) if (b.bank.readable(i)) {
                    out.readable |= bit(i);
                    if (b.bank.read(i)) out.high |= bit(i);
                }
                break;
            case Interface::i2c: out.i2cHz=c.i2cHz; break;
            case Interface::spi: out.spiMask=!!c.spiHz[0] | (!!c.spiHz[1]<<1); break;
        }
        return kIOReturnSuccess;
    }
    if (op==RP1I2CTransfer) {
        if (!c.i2cHz) return kIOReturnOffline;
        auto wait=[&b](uint32_t mask, uint64_t remUs){
            if (b.irq.enabled & bit(kI2cVector))
                waitBusIrq(b.wire, i2c::kDwIcIntrMask, i2c::kDwIcRawIntrStat, b.i2cIrq, mask, remUs);
        };
        auto result=i2c::transfer(b.wire,now_usec,c.busClock,c.i2cHz,n,r.bytes,r.writeCount,
                                  out.bytes,r.readCount,wait);
        return report(result,r.readCount,c.i2cHz,out);
    }
    if (op==RP1I2CPins) return transferOverPins(client,r,out);
    if (op==RP1SPIPins) return shiftOverPins(client,r,out);
    if (op==RP1SPITransfer) {
        if (!c.spiHz[n]) return kIOReturnOffline;
        for (auto *d=c.targets;d;d=d->next)
            if (d->spi && d->address==n && d->mode!=r.mode) return kIOReturnBadArgument;
        if (r.hz>c.spiHz[n] || !spi::divisor(c.busClock,r.hz)) return kIOReturnBadArgument;
        auto select=[&pins,n](bool on){ pins.set(8-n,!on); };
        auto wait=[&b](uint32_t mask, uint64_t remUs){
            if (b.irq.enabled & bit(kSpiVector))
                waitBusIrq(b.ssi, 0x2c, 0x34, b.spiIrq, mask, remUs);
        };
        if (!spi::exchange(b.ssi,now_usec,select,c.busClock,r.hz,r.mode,n,r.bytes,
                           out.bytes,r.writeCount,wait)) return kIOReturnIOError;
        out.hz=c.busClock/spi::divisor(c.busClock,r.hz);
        out.count=r.readCount;
        return kIOReturnSuccess;
    }
    if (op==RP1Claim)
        return claims.claim(pins,n,client,r.bias,r.direction,r.level) ?
               kIOReturnSuccess : kIOReturnExclusiveAccess;
    if (claims.owner[n]!=client) return kIOReturnNotOpen;
    if ((b.shifter.pins & bit(n)) && op!=RP1Read && op!=RP1Release && (op!=RP1Watch || r.level)) return kIOReturnBadArgument;
    switch (op) {
        case RP1Read: out.level=pins.read(n); break;
        case RP1Write:
            if (!(claims.outputs & bit(n))) return kIOReturnBadArgument;
            pins.set(n,r.level);
            stopPulse(n);
            stopClock(n);
            break;
        case RP1Pulse:
            if (!(claims.outputs & ~b.watched & bit(n))) return kIOReturnBadArgument;
            if (!b.pulses.prepare(b.clocks,udelay)) return kIOReturnOffline;
            // GPIO14 and 18 share a channel, and so do 15 and 19. Check first, so that a refused pin goes on as before.
            if (!b.pulses.available(n)) return kIOReturnExclusiveAccess;
            stopClock(n);
            b.pulses.run(n,r.periodNs,r.highNs);
            pins.select(n,pwm::output(n).function);
            break;
        case RP1Clock:
            if (!(claims.outputs & ~b.watched & bit(n))) return kIOReturnBadArgument;
            if (!b.pulses.prepare(b.clocks,udelay)) return kIOReturnOffline;
            // GPIO4 and 20 share a clock, and so do 5, 18 and 21.
            if (!b.outputs.available(b.clocks,n)) return kIOReturnExclusiveAccess;
            stopPulse(n);
            b.outputs.run(b.clocks,n,r.hz);
            pins.select(n,clockout::output(n).function);
            out.hz=clockout::rate(clockout::divider(r.hz));
            break;
        case RP1Release: releasePin(n,client); break;
        case RP1Watch:
            if (!(b.irq.enabled&1)) return kIOReturnOffline;
            // A pin that switches by itself would interrupt all the time.
            if ((b.pulses.running() | b.outputs.running() | b.wires.running()) & bit(n)) return kIOReturnBadArgument;
            watch(n,r.level);
            break;
        default: return kIOReturnUnsupported;
    }
    return kIOReturnSuccess;
}

// Register the wait under the same lock as the ISR. Release both locks
// before blocking, then recheck ownership in case the connection closed.
IOReturn collect(void *client,const RP1Request &r,RP1Reply &out) {
    auto &b=*board;
    const auto n=r.target;
    uint64_t deadline,delta;
    kpi_clock_get_uptime(&deadline);
    kpi_nanoseconds_to_absolutetime(uint64_t(r.timeoutMs)*1000000,&delta);
    deadline+=delta;
    bool wait=r.timeoutMs!=0;
    for (;;) {
        int result;
        {
            platform::ScopedIoLock guard(b.lock);
            if (connection(client).closed || b.claims.owner[n]!=client) return kIOReturnNotOpen;
            if (!(b.watched&bit(n))) return kIOReturnNotReady;
            EdgeGuard events;
            auto &record=b.events[n];
            if (!wait || !record.empty()) {
                out.version=RP1Version;
                record.take(out);
                return kIOReturnSuccess;
            }
            result=kpi_assert_wait_deadline(&record,2,deadline);
        }
        if (result==kThreadWaiting) result=kpi_thread_block(nullptr);
        if (result==kThreadTimedOut) wait=false;
        else if (result!=kThreadAwakened) return kIOReturnAborted;
    }
}

IOReturn invoke(void *client, uint32_t op, IOExternalMethodArguments *args,
                IOExternalMethodDispatch *, OSObject *, void *) {
    if (!args || args->scalarInputCount || args->scalarOutputCount || args->asyncWakePort ||
        args->structureInputDescriptor || args->structureOutputDescriptor ||
        !args->structureInput || !args->structureOutput ||
        args->structureInputSize!=sizeof(RP1Request) || args->structureOutputSize!=sizeof(RP1Reply))
        return kIOReturnBadArgument;
    if (!accepts(connection(client).port,op)) return kIOReturnUnsupported;
    if (!permits(op,connection(client).localUser,kpi_kauth_getuid())) return kIOReturnNotPrivileged;
    RP1Request request;
    mem_copy(&request,args->structureInput,sizeof(request));
    if (!valid(op,request)) return kIOReturnBadArgument;
    RP1Reply out;
    mem_zero(&out,sizeof(out));
    IOReturn result;
    if (op==RP1Edges) result=collect(client,request,out);
    else {
        platform::ScopedIoLock guard(board->lock);
        result=dispatch(client,op,request,out);
        // Next to IOUserClientCreator, this tells which program has a pin.
        if (!result && (op==RP1Claim || op==RP1Release))
            kpi_IORegistryEntry_setPropU64(static_cast<IOService *>(client),"GPIOPinMask",board->claims.of(client),32);
    }
    if (!result) mem_copy(args->structureOutput,&out,sizeof(out));
    else args->structureOutputSize=0;
    return result;
}

void reclaim(void *client) {
    platform::ScopedIoLock guard(board->lock);
    if (connection(client).closed) return;
    connection(client).closed=true;
    if (connection(client).port==Interface::gpio)
        for (unsigned i=0;i<pinCount;++i) releasePin(i,client);
}
IOReturn close(void *client) {
    reclaim(client);
    kpi_IORegistryEntry_setPropU64(static_cast<IOService *>(client),"GPIOPinMask",0,32);
    kpi_IOService_terminate(static_cast<IOService *>(client),0);
    return kIOReturnSuccess;
}
void destroy(void *client) {
    reclaim(client);
    auto base=reinterpret_cast<void (*)(void *)>(kpi_vtable_IOUserClient[2+kpi::kSlotDtorD1]);
    base(client);
    kpi_IOFreeData(client,board->clientBytes);
}
IOReturn open(void *self, task_t task, void *security, uint32_t type, OSDictionary *props,
              IOUserClient **handler) {
    if (!handler) return kIOReturnBadArgument;
    *handler=nullptr;
    auto &b=*board;
    if (type || !self) return kIOReturnUnsupported;
    auto *provider=static_cast<IOService *>(self);
    Interface port;
    if (provider==b.gpio.node) port=Interface::gpio;
    else if (provider==b.i2c.node) port=Interface::i2c;
    else if (provider==b.spi.node) port=Interface::spi;
    else return kIOReturnUnsupported;
    auto *client=static_cast<IOService *>(kpi_IOMallocData(b.clientBytes));
    if (!client) return kIOReturnNoMemory;
    mem_zero(client,b.clientBytes);
    kpi_IOUserClient_ctor(client,b.clientClass.as_meta());
    connection(client).port=port;
    connection(client).localUser=!kpi_IOUserClient_clientHasPrivilege(security,"local"); // kIOClientPrivilegeLocalUser
    install_vptr(client,b.clientMethods);
    kpi_OSMetaClass_instanceConstructed(b.clientClass.as_meta());
    if (kpi_IOUserClient_initWithTask4(client,task,security,type,props) && kpi_IOService_attach(client,provider)) {
        if (kpi_IOService_start(client,provider)) {
            *handler=reinterpret_cast<IOUserClient *>(client);
            return kIOReturnSuccess;
        }
        kpi_IOService_detach(client,provider);
    }
    kpi_OSObject_release(reinterpret_cast<OSObject *>(client));
    return kIOReturnError;
}
IOReturn basic(void *self, task_t task, void *security, uint32_t type, IOUserClient **handler) {
    return open(self,task,security,type,nullptr,handler);
}
OSObject *noFactory(const OSMetaClass *) { return nullptr; }
const OSMetaClass *meta(void *self) {
    auto &b=*board;
    if (self==b.gpio.node) return b.gpio.type.as_meta();
    if (self==b.i2c.node) return b.i2c.type.as_meta();
    return b.spi.type.as_meta();
}
const OSMetaClass *clientMeta(void *) { return board->clientClass.as_meta(); }

bool prepareClients(Controller &b) {
    const auto base=kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_IOUserClient);
    if (!base || base>8192) return false;
    b.clientBytes=base+16;
    static_assert(sizeof(Connection)<=16);
    auto *mod=kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!mod) return false;
    const bool ready=b.clientClass.init("PectinRP1IOClient",&kpi_gMetaClass_IOUserClient,b.clientBytes,noFactory);
    if (kpi_OSMetaClass_postModLoad(mod) || !ready) return false;
    b.clientMethods=clone_vtable(kpi_vtable_IOUserClient,kpi::kVtableSlotsIOUserClient);
    if (!b.clientMethods) return false;
    set_vslot(b.clientMethods,kpi::kSlotDtorD0,destroy);
    set_vslot(b.clientMethods,kpi::kSlotGetMetaClass,clientMeta);
    set_vslot(b.clientMethods,kpi::kSlotUCClientClose,close);
    set_vslot(b.clientMethods,kpi::kSlotUCExternalMethod,invoke);
    return true;
}

IOService *create(Service &s,const char *type,const char *name,const char *compatible,
                  unsigned offset,unsigned pins) {
    auto *parent=rp1::provider();
    const auto bytes=kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_IOService);
    if (!parent || !bytes || bytes>8192) return nullptr;
    auto *mod=kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!mod) return nullptr;
    const bool ready=s.type.init(type,&kpi_gMetaClass_IOService,bytes,noFactory);
    if (kpi_OSMetaClass_postModLoad(mod) || !ready) return nullptr;
    auto *methods=clone_vtable(kpi_vtable_IOService,kpi::kVtableSlotsIOService);
    if (!methods) return nullptr;
    set_vslot(methods,kpi::kSlotGetMetaClass,meta);
    set_vslot(methods,kpi::kSlotNewUserClient5,open);
    set_vslot(methods,kpi::kSlotNewUserClient4,basic);
    s.node=static_cast<IOService *>(kpi_IOMallocData(bytes));
    auto *svc=s.node;
    if (!svc) return nullptr;
    mem_zero(svc,bytes);
    kpi_IOService_ctor(svc,s.type.as_meta());
    install_vptr(svc,methods);
    kpi_OSMetaClass_instanceConstructed(s.type.as_meta());
    if (!kpi_IOService_init(svc,nullptr)) return s.node=nullptr;
    kpi_IORegistryEntry_setName(svc,name,nullptr);
    kpi_IORegistryEntry_setPropStr(svc,"IOClass",type);
    kpi_IORegistryEntry_setPropStr(svc,"IOUserClientClass","PectinRP1IOClient");
    kpi_IORegistryEntry_setPropStr(svc,"compatible",compatible);
    kpi_IORegistryEntry_setPropU64(svc,"RP1RegisterOffset",offset,32);
    kpi_IORegistryEntry_setPropU64(svc,"GPIOPinMask",pins,32);
    if (!kpi_IOService_attach(svc,parent)) return s.node=nullptr;
    if (!kpi_IOService_start(svc,parent)) {
        kpi_IOService_detach(svc,parent);
        return s.node=nullptr;
    }
    return svc;
}

const OSMetaClass *peripheralMeta(void *) { return board->peripheralClass.as_meta(); }

// Only the firmware can identify a target on these buses. Publish matching
// properties without sending any traffic, even to an address that would ACK.
void publishTargets(Controller &b) {
    if (!b.config.targets) return;
    const auto bytes=kpi_OSMetaClass_getClassSize(&kpi_gMetaClass_IOService);
    if (!bytes || bytes>8192) return;
    auto *mod=kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!mod) return;
    constexpr auto type="PectinRP1Peripheral";
    const bool ready=b.peripheralClass.init(type,&kpi_gMetaClass_IOService,bytes,noFactory);
    if (kpi_OSMetaClass_postModLoad(mod) || !ready) return;
    auto *methods=clone_vtable(kpi_vtable_IOService,kpi::kVtableSlotsIOService);
    if (!methods) return;
    set_vslot(methods,kpi::kSlotGetMetaClass,peripheralMeta);
    for (auto *d=b.config.targets;d;d=d->next) {
        auto *parent=d->spi ? b.spi.node : b.i2c.node;
        if (!parent || !d->compatible[0] || (d->spi && !b.config.spiHz[d->address])) continue;
        auto *svc=static_cast<IOService *>(kpi_IOMallocData(bytes));
        if (!svc) return;
        mem_zero(svc,bytes);
        kpi_IOService_ctor(svc,b.peripheralClass.as_meta());
        install_vptr(svc,methods);
        kpi_OSMetaClass_instanceConstructed(b.peripheralClass.as_meta());
        if (!kpi_IOService_init(svc,nullptr)) continue;
        kpi_IORegistryEntry_setName(svc,d->compatible,nullptr);
        kpi_IORegistryEntry_setPropStr(svc,"IOClass",type);
        kpi_IORegistryEntry_setPropStr(svc,"compatible",d->compatible);
        kpi_IORegistryEntry_setPropU64(svc,d->spi ? "ChipSelect" : "I2CAddress",d->address,32);
        if (d->spi) {
            kpi_IORegistryEntry_setPropU64(svc,"MaxClockFrequency",d->hz,32);
            kpi_IORegistryEntry_setPropU64(svc,"SPIMode",d->mode,32);
        }
        if (!kpi_IOService_attach(svc,parent)) continue;
        if (kpi_IOService_start(svc,parent)) kpi_IOService_registerService(svc,0);
        else kpi_IOService_detach(svc,parent);
    }
}

void publishControllers(Controller &b) {
    const auto &c=b.config;
    if (!prepareClients(b)) return;
    if (auto *s=create(b.gpio,RP1_GPIO_SERVICE,"gpio","raspberrypi,rp1-gpio",0xd0000,
                       ((1u<<pinCount)-1)&~c.reserved)) {
        kpi_IORegistryEntry_setPropU64(s,"ReservedGPIO",c.reserved,32);
        kpi_IORegistryEntry_setPropU64(s,"ConflictGPIO",c.conflict,32);
        kpi_IORegistryEntry_setPropBool(s,"EdgeInterrupts",b.irq.enabled&1);
        kpi_IOService_registerService(s,0);
    }
    if (c.i2cHz) {
        if (auto *s=create(b.i2c,RP1_I2C_SERVICE,"i2c1","snps,designware-i2c",0x74000,i2cPins)) {
            kpi_IORegistryEntry_setPropU64(s,"ClockFrequency",c.i2cHz,32);
            kpi_IOService_registerService(s,0);
        }
    }
    if (c.spiHz[0] || c.spiHz[1]) {
        if (auto *s=create(b.spi,RP1_SPI_SERVICE,"spi0","snps,dw-apb-ssi",0x50000,spiPins)) {
            kpi_IORegistryEntry_setPropU64(s,"ChipSelectMask",!!c.spiHz[0] | (!!c.spiHz[1]<<1),32);
            kpi_IOService_registerService(s,0);
        }
    }
}
} // namespace

void start() noexcept {
    const auto &plan=bootdev::ports();
    if (!plan.valid || board) return;
    const auto base=rp1::base();
    if (!base || !rp1::provider()) return;
    board=static_cast<Controller *>(kpi_IOMallocData(sizeof(Controller)));
    if (!board) return;
    auto &b=*board;
    mem_zero(&b,sizeof(b));
    auto &pins=b.bank;
    b.lock=kpi_IOLockAlloc();
    if (!b.lock || !pins.control.map(base+0xd0000,0x4000) || !pins.rio.map(base+0xe0000,0x4000) ||
        !pins.pads.map(base+0xf0000,0x80) || !b.clocks.map(base+0x18000,0x200) ||
        pins.control.rd32(4)==UINT32_MAX) return;
    b.pulses.mapped=b.pulses.control.map(base+pwm::offset,0x100);
    auto &c=b.config;
    c=plan;
    // A firmware owner may already be driving a pad independently of
    // pinctrl. Never take it away, even if a controller node requests it.
    for (unsigned i=0;i<pinCount;++i) {
        if (pins.available(i)) continue;
        if (i<2 && !(c.uarts&bit(1))) continue;
        if ((uartPins(0,false)&bit(i)) && uartlog::g_uart.physical==uartlog::headerPA) continue;
        c.reserve(bit(i));
    }
    c.resolve();
    b.claims.reserved=c.reserved;
    if (c.i2cHz) {
        if (!b.wire.map(base+0x74000,0x1000) || b.wire.rd32(0xfc)!=0x44570140u) c.i2cHz=0;
        else for (unsigned i=2;i<=3;++i) pins.mux(i,3,RP1PullUp);
    }
    if (c.spiHz[0] || c.spiHz[1]) {
        if (!b.ssi.map(base+0x50000,0x130) || b.ssi.rd32(8)!=0) c.spiHz[0]=c.spiHz[1]=0;
        else {
            for (unsigned i=0;i<2;++i) if (c.spiHz[i]) pins.mux(8-i,5,RP1PullUp,true,true);
            for (unsigned i=9;i<=11;++i) pins.mux(i,0,RP1NoPull,false,false,true);
        }
    }
    b.edgeLock=kpi_IOSimpleLockAlloc();
    if (c.interruptMap && b.edgeLock && !pins.control.rd32(0x11c) &&
        !pins.control.rd32(0x120) && b.irq.prepare(base)) {
        b.irq.route(0,gpioInterrupt,nullptr);
        if (c.i2cHz) b.irq.route(kI2cVector, i2cInterrupt, nullptr);
        if (c.spiHz[0] || c.spiHz[1]) b.irq.route(kSpiVector, spiInterrupt, nullptr);
        publishSerial();
    } else c.uarts=0;
    publishControllers(b);
    publishTargets(b);
}
} // namespace pectin::header
