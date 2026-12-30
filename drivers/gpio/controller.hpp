#pragma once
#include "vma2_kpi.hpp"
#include "header_config.hpp"
#include "pins.hpp"
#include "edge_log.hpp"
#include "pwm.hpp"
#include "clock.hpp"
#include "wires.hpp"
#include "spi_pins.hpp"
#include "rp1_msi.hpp"

namespace pectin::header {
struct Interrupts {
    IOService *nub;
    uint32_t enabled;
    bool prepare(uint64_t base);
    bool route(unsigned vector, IOInterruptHandlerFn handler, void *argument);
    void acknowledge(unsigned vector) {
        rp1::msi::acknowledge(source(vector));
    }
};
struct Service {
    IOService *node;
    CustomMetaClass type;
};
struct Controller {
    Interrupts irq;
    IOSimpleLock *edgeLock;
    uint32_t watched;
    EdgeLog events[pinCount];
    Bank<MmioRegion> bank;
    Config config;
    IOLock *lock;
    Claims claims;
    MmioRegion wire, ssi, clocks;
    pwm::Generator<MmioRegion> pulses;
    clockout::Generator outputs;
    wires::Buses<MmioRegion> wires;
    spipins::Bus<MmioRegion> shifter;
    bool i2cIrq, spiIrq;
    Service gpio, i2c, spi;
    CustomMetaClass clientClass, serialClass, peripheralClass;
    uint64_t *clientMethods, *serialMethods;
    uint32_t clientBytes;
};
extern Controller *board;
void publishSerial();
} // namespace pectin::header
