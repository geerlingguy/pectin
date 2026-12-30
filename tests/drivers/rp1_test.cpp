#include "rp1_endpoint.hpp"
#include "rp1_msi.hpp"
#include "requests.hpp"
#include <initializer_list>
#include <cassert>
#include <cstdio>

using namespace pectin;

struct Bridge {
    uint32_t regs[0x9004 / 4]{};
    uint32_t &at(unsigned offset) { return regs[offset / 4]; }
    uint32_t rd32(unsigned offset) {
        if (offset >= 0x8000 && offset < 0x9000) assert(at(0x9000) == (((at(0x18) >> 8) & 255) << 20));
        return at(offset);
    }
    void wr32(unsigned offset, uint32_t value) {
        assert(offset == 0x18 || offset == 0x9000);
        at(offset) = value;
    }
    Bridge() {
        at(0x9000) = 0xc0ffee;
        at(0x4068) = 0x30;
        at(0x8000) = 0x00011de4;
        at(0x8004) = 0x100006;
        at(0x8008) = 0x02000002;
        at(0x8014) = at(0x400c) = 0x80000000;
        at(0x4080) = at(0x4084) = 0x1c;
        at(0x4070) = 0xf00000;
    }
    rp1::Endpoint inspect() {
        const auto buses = at(0x18), index = at(0x9000);
        auto ep = rp1::discover(*this);
        assert(at(0x18) == buses && at(0x9000) == index);
        return ep;
    }
};

struct Registers {
    uint32_t values[0x1000 / 4]{};
    uint32_t rd32(unsigned offset) const { return values[offset / 4]; }
    unsigned readOnly = ~0u;
    void wr32(unsigned offset, uint32_t value) {
        if (offset != readOnly) values[offset / 4] = value;
    }
};

static void check_message_window() {
    struct Host {
        uint32_t regs[0x412c / 4]{};
        unsigned writes = 0;
        uint32_t rd32(unsigned offset) const { return regs[offset / 4]; }
        void wr32(unsigned offset, uint32_t value) {
            constexpr unsigned order[] = {0x40f0, 0x40ec, 0x4128, 0x4124};
            assert(writes < 4 && offset == order[writes]);
            ++writes;
            regs[offset / 4] = value;
        }
    };
    Host host;
    assert(rp1::msi::map_message_window(host));
    assert(host.rd32(0x40ec) == 0xfffff01c && host.rd32(0x40f0) == 0xff);
    assert(host.rd32(0x4124) == 0x130001 && host.rd32(0x4128) == 0x10);
    for (unsigned offset : {0x40ec, 0x40f0, 0x4124, 0x4128}) {
        Host busy;
        busy.regs[offset / 4] = 1;
        assert(!rp1::msi::map_message_window(busy) && !busy.writes);
    }
}

static void check_interrupts() {
    using namespace rp1::msi;
    Registers table, apbs, mip;
    for (unsigned i = 0; i < 64; ++i) table.wr32(i * 16 + 12, 1);
    mip.wr32(0x40, ~0u);
    mip.wr32(0x50, ~0u);
    assert(program(table, apbs, mip, 64, 0, 0, Trigger::level));
    assert(!program(table, apbs, mip, 33, usb0, usb0, Trigger::edge, usbLines));
    assert(table.rd32(16 * usb0 + 12) == 1);
    table.readOnly = 16 * 33 + 12;
    assert(!program(table, apbs, mip, 64, usb0, usb0, Trigger::edge, usbLines));
    for (unsigned i = 31; i <= 34; ++i) {
        assert(table.rd32(16 * i + 12) == 1 && apbs.rd32(0x808 + 4 * i) == 0);
    }
    assert(apbs.rd32(0x808) == 9);
    table.readOnly = ~0u;
    assert(program(table, apbs, mip, 64, usb0, usb0, Trigger::edge, usbLines));
    assert(program(table, apbs, mip, 64, usb1, usb1, Trigger::edge, usbLines));
    assert(program(table, apbs, mip, 64, 45, 5, Trigger::level));
    assert(intid(usb0) == 191 && intid(usb1) == 196);
    for (auto line : {31u, 32u, 33u, 34u, 36u, 37u, 38u, 39u}) {
        assert(table.rd32(16 * line) == 0xfffff000 && table.rd32(16 * line + 4) == 0xff);
        assert(table.rd32(16 * line + 8) == (line < 35 ? 31u : 36u) && table.rd32(16 * line + 12) == 0);
        assert(apbs.rd32(0xc08 + 4 * line) == 8 && apbs.rd32(0x808 + 4 * line) == 1);
    }
    assert(table.rd32(16 * 30 + 12) == 1 && table.rd32(16 * 35 + 12) == 1 && table.rd32(16 * 40 + 12) == 1);
    assert(apbs.rd32(0x808) == 9 && apbs.rd32(0x808 + 4 * 45) == 9);
    assert(table.rd32(16 * 45 + 8) == 5);
    assert(mip.rd32(0x20) == 0x80000021 && mip.rd32(0x30) == 0x10);
    assert(mip.rd32(0x40) == ~0x80000021u && mip.rd32(0x50) == ~0x10u);
    assert(mip.rd32(0x60) == 0x80000021 && mip.rd32(0x70) == 0x10);
    // Multi-line level routing (DWC3 xHCI interrupters) enables IACK on every line.
    Registers ltable, lapbs, lmip;
    for (unsigned i = 0; i < 64; ++i) ltable.wr32(i * 16 + 12, 1);
    lmip.wr32(0x40, ~0u);
    lmip.wr32(0x50, ~0u);
    assert(program(ltable, lapbs, lmip, 64, usb0, usb0, Trigger::level, usbLines));
    for (unsigned line = usb0; line < usb0 + usbLines; ++line) {
        assert(ltable.rd32(16 * line + 8) == usb0 && ltable.rd32(16 * line + 12) == 0);
        assert(lapbs.rd32(0xc08 + 4 * line) == 0 && lapbs.rd32(0x808 + 4 * line) == 9);
    }
    assert(!program(table, apbs, mip, 64, usb0, 1, Trigger::edge));
    assert(!program(table, apbs, mip, 36, 36, 36, Trigger::edge));
    assert(!program(table, apbs, mip, 64, 1, 64, Trigger::edge));
    apbs.wr32(8 + 4, 1);
    assert(!program(table, apbs, mip, 64, 1, 1, Trigger::edge));
    puts("PASS RP1 MSI-X edge and level routing across both MIP0 banks");
}

int main() {
    check_message_window();
    check_interrupts();
    Bridge h;
    auto ep = h.inspect();
    assert(ep.base == 0x1c00000000 && ep.classRevision == 0x02000002);
    // Retain a different firmware bus, class and BAR offset. The RP1 probe
    // must not read any MAC registers or require an Ethernet class.
    h.at(0x18) = 0x30300;
    h.at(0x8008) = 0x08800003;
    h.at(0x8014) += 0x400000;
    ep = h.inspect();
    assert(ep.base == 0x1c00400000 && ep.classRevision == 0x08800003);
    for (auto off : {0x4068, 0x8000, 0x8004, 0x8014, 0x4070}) {
        Bridge missing;
        missing.at(off) = 0;
        assert(!missing.inspect().base);
    }
    h.at(0x8014) = 0x81000000;
    assert(!h.inspect().base);
    using namespace header;
    for (unsigned op = 0; op <= RP1SPIPins + 1; ++op) {
        assert(accepts(Interface::i2c, op) == (op == RP1Inventory || op == RP1I2CTransfer));
        assert(accepts(Interface::spi, op) == (op == RP1Inventory || op == RP1SPITransfer));
        assert(accepts(Interface::gpio, op) == (op <= RP1Edges || op == RP1Watch || op == RP1Pulse || op == RP1Clock || op == RP1I2CPins || op == RP1SPIPins));
        assert(permits(op, true, 501) && permits(op, false, 0));
        assert(permits(op, false, 501) == (op == RP1Inventory));
    }
    puts("PASS RP1 discovery, bus restoration, ranges and controller isolation");
}
