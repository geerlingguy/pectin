#pragma once
#include "firmware_tree.hpp"
#include "rp1_targets.hpp"
#include "rp1_interrupts.hpp"

namespace pectin::header {
constexpr char gpio[] = "/axi/pcie@1000120000/rp1/gpio@d0000";
constexpr char clockPath[] = "/axi/pcie@1000120000/rp1/clocks@18000";
constexpr char i2cPath[] = "/axi/pcie@1000120000/rp1/i2c@74000";
constexpr char spiPath[] = "/axi/pcie@1000120000/rp1/spi@50000";
constexpr uint32_t i2cPins = 3u << 2, spiPins = 31u << 7;
constexpr unsigned txPin(unsigned i) { return i ? (i-1)*4 : 14; }
constexpr uint32_t uartPins(unsigned i, bool flow) { return (flow ? 15u : 3u) << txPin(i); }
constexpr uint32_t uartOffset(unsigned i) { return 0x30000 + 0x4000*i; }

struct Config {
    uint32_t reserved, conflict, busClock, i2cHz, spiHz[2];
    uint8_t uarts, flow;
    bool valid, interruptMap;
    Target *targets;
    void reserve(uint32_t pins) {
        conflict |= reserved & pins;
        reserved |= pins;
    }
    void resolve() {
        if (conflict & spiPins) spiHz[0]=spiHz[1]=0;
        if (conflict & i2cPins) i2cHz=0;
        for (unsigned i=0; i<5; ++i)
            if (conflict & uartPins(i,flow & (1u<<i))) uarts &= ~(1u<<i);
    }
};
inline uint32_t number(firmware::FdtValue v) {
    return v.size==4 ? firmware::load_be32(v.bytes) : 0;
}
inline uint32_t rate(firmware::Tree t, unsigned clock) {
    const auto id=t.ph(clockPath);
    auto clocks=t.get(clockPath,"assigned-clocks"), rates=t.get(clockPath,"assigned-clock-rates");
    if (!id || !rates.size || rates.size%4 || clocks.size!=rates.size*2) return 0;
    for (unsigned n=0;n<rates.size;n+=4)
        if (firmware::load_be32(clocks.bytes+2*n)==id && firmware::load_be32(clocks.bytes+2*n+4)==clock)
            return firmware::load_be32(rates.bytes+n);
    return 0;
}

struct SerialGroup { const char *path,*data,*flow; };
constexpr SerialGroup groups[] = {
#define SERIAL_GROUP(addr,pair,extra) {"/axi/pcie@1000120000/rp1/serial@" addr, \
    "/axi/pcie@1000120000/rp1/gpio@d0000/rp1_uart" pair, \
    "/axi/pcie@1000120000/rp1/gpio@d0000/rp1_uart" extra}
    SERIAL_GROUP("30000","0_14_15","0_ctsrts_16_17"),
    SERIAL_GROUP("34000","1_0_1","1_ctsrts_2_3"),
    SERIAL_GROUP("38000","2_4_5","2_ctsrts_6_7"),
    SERIAL_GROUP("3c000","3_8_9","3_ctsrts_10_11"),
    SERIAL_GROUP("40000","4_12_13","4_ctsrts_14_15")
#undef SERIAL_GROUP
};

inline constexpr unsigned kI2cVector = 9u;
inline constexpr unsigned kSpiVector = 10u;
// I2C0 to 3 of pins that a program turns into a bus
inline constexpr unsigned kWireVector = 11u;
// SPI1 of pins that a program turns into a bus
inline constexpr unsigned kShiftVector = 15u;

constexpr unsigned source(unsigned vector) {
    return vector == 0 ? 0 : vector == 1 ? 25 : vector == kI2cVector ? 8 : vector == kSpiVector ? 19 : vector == kShiftVector ? 20 :
           vector >= kWireVector ? vector - kWireVector + 7 : 40 + vector;
}
static_assert(source(kI2cVector) == 8 && source(kSpiVector) == 19 && source(kWireVector + 3) == 10 && source(kShiftVector) == 20);

inline Config discover(firmware::Tree t, bool headerConsole,Target *targets=nullptr) {
    using namespace firmware;
    Config c{};
    const auto g=t.ph(gpio), clk=t.ph(clockPath);
    if (!g || !clk || !t.enabled("/axi/pcie@1000120000") || !t.enabled("/axi/pcie@1000120000/rp1") ||
        !t.enabled(gpio) || !t.enabled(clockPath) || !text(t.get(gpio,"compatible"),"raspberrypi,rp1-gpio") ||
        !cells(t.get(gpio,"reg"),{0xc0u,0x400d0000u,0u,0xc000u,0xc0u,0x400e0000u,0u,0xc000u,
                                 0xc0u,0x400f0000u,0u,0xc000u})) return c;
    c.valid=true;
    c.targets=targets;
    c.interruptMap=rp1::supportsMsi(t) && cells(t.get(gpio,"interrupts"),{0u,4u,1u,4u,2u,4u});
    const auto oscillator=t.ph("/clocks/clk_xosc");
    const bool uartClock=oscillator && cells(t.get(clockPath,"clocks"),{oscillator}) &&
        cells(t.get("/clocks/clk_xosc","clock-frequency"),{50000000u});
    c.busClock=rate(t,12);
    if (headerConsole) c.reserve(uartPins(0,false));
    for (unsigned i=0; i<5; ++i) {
        const auto &s=groups[i];
        if (!t.enabled(s.path) || !t.get(s.path,"reg").bytes || (!i && headerConsole)) continue;
        const auto mux=t.get(s.path,"pinctrl-0");
        const auto pair=t.ph(s.data), extra=t.ph(s.flow);
        const bool flow=extra && cells(mux,{pair,extra});
        c.reserve(uartPins(i,flow));
        if (!uartClock || !cells(t.get(s.path,"interrupts"),{source(i+1),4u}) || !pair || (!flow && !cells(mux,{pair})) ||
            !text(t.get(s.path,"compatible"),"arm,pl011-axi") ||
            !cells(t.get(s.path,"reg"),{0xc0u,0x40000000u+uartOffset(i),0u,0x100u}) ||
            !cells(t.get(s.path,"clocks"),{clk,15u,clk,6u})) continue;
        c.uarts|=1u<<i;
        if (flow) c.flow|=1u<<i;
    }
    // ID_SD and ID_SC belong to HAT discovery unless firmware explicitly
    // assigned UART1. Never sell these pins as general GPIO.
    c.reserved|=3;
    if (t.enabled(i2cPath) && t.get(i2cPath,"reg").bytes) {
        c.reserve(i2cPins);
        const auto group=t.ph("/axi/pcie@1000120000/rp1/gpio@d0000/rp1_i2c1_2_3");
        const auto hz=number(t.get(i2cPath,"clock-frequency"));
        if (group && c.busClock && (hz==100000 || hz==400000) &&
            text(t.get(i2cPath,"compatible"),"snps,designware-i2c") &&
            cells(t.get(i2cPath,"pinctrl-0"),{group}) && cells(t.get(i2cPath,"clocks"),{clk,12u}) &&
            cells(t.get(i2cPath,"reg"),{0xc0u,0x40074000u,0u,0x1000u})) c.i2cHz=hz;
    }
    if (t.enabled(spiPath) && t.get(spiPath,"reg").bytes) {
        c.reserve(spiPins);
        const auto lines=t.ph("/axi/pcie@1000120000/rp1/gpio@d0000/rp1_spi0_gpio9");
        const auto cs=t.ph("/axi/pcie@1000120000/rp1/gpio@d0000/rp1_spi0_cs_gpio7");
        if (lines && cs && c.busClock && text(t.get(spiPath,"compatible"),"snps,dw-apb-ssi") &&
            cells(t.get(spiPath,"reg"),{0xc0u,0x40050000u,0u,0x130u}) &&
            cells(t.get(spiPath,"clocks"),{clk,12u}) && cells(t.get(spiPath,"pinctrl-0"),{lines,cs}) &&
            cells(t.get(spiPath,"cs-gpios"),{g,8u,1u,g,7u,1u})) {
            for (unsigned i=0;i<2;++i) {
                const char *path=i ? "/axi/pcie@1000120000/rp1/spi@50000/spidev@1" :
                                     "/axi/pcie@1000120000/rp1/spi@50000/spidev@0";
                if (t.enabled(path) && cells(t.get(path,"reg"),{i}) && text(t.get(path,"compatible"),"spidev"))
                    c.spiHz[i]=number(t.get(path,"spi-max-frequency"));
                for (auto *d=targets;d;d=d->next) {
                    if (!d->spi || d->address!=i) continue;
                    // A chip select must have just one enabled owner.
                    c.spiHz[i]=c.spiHz[i] ? 0 : d->hz;
                }
            }
        }
    }
    c.resolve();
    return c;
}
} // namespace pectin::header
