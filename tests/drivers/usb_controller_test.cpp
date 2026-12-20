#include "xhci_handoff.hpp"
#include <cassert>
#include <cstdio>

using namespace pectin::xhci;
namespace {
struct Registers {
    uint32_t data[0x10000 / 4]{};
    unsigned writes{}, calls{};
    uint32_t rd32(uint32_t offset) {
        ++calls;
        return at(offset);
    }
    void wr32(uint32_t offset, uint32_t value) {
        ++writes;
        at(offset) = value;
    }
    uint32_t &at(uint32_t offset) {
        assert(offset < sizeof data && !(offset & 3));
        return data[offset / 4];
    }
};

void probe() {
    Registers io;
    for (unsigned length = 0; length < 256; ++length) {
        io.data[0] = 0x01100000 | length;
        io.calls = 0;
        const auto cap = host::probe(io);
        assert(cap.valid() == (length >= 32 && length <= 128));
        if (!cap.valid()) assert(io.calls == 1);
    }
    io.data[0] = 0xffff0040;
    assert(!host::probe(io).valid());
    io.data[0] = 0x40;
    assert(!host::probe(io).valid());
    io.data[0] = 0x1100040;
    for (unsigned i = 0; i <= 0x7ff; ++i) {
        io.data[1] = 0xff0000ff | (i << 8);
        io.data[6] = 0x567f;
        const auto cap = host::probe(io);
        assert(cap.interrupters == i && cap.runtime == 0x5660);
    }
}

void handoff() {
    Registers io;
    io.data[0] = 0x01100040;
    const auto caps = host::probe(io);
    auto &cmd = io.at(0x40);
    auto &sts = io.at(0x44);
    unsigned elapsed = 0;
    bool progress = false;
    auto delay = [&](unsigned us) {
        elapsed += us;
        if (!progress) return;
        if (us == 100) {
            assert(cmd == 0);
            sts = 1;
        } else if (cmd == 2) {
            cmd = 0;
            sts = 0x801; // HCRST cleared before CNR
        } else
            sts = 1;
    };
    host::Controller<Registers, decltype(delay)> controller{io, caps, delay};
    cmd = ~0u;
    assert(!controller.prepareHandoff() && !io.writes);
    cmd = 0x40d;
    sts = 0x800;
    assert(!controller.prepareHandoff() && !io.writes);
    sts = 0x18;
    assert(!controller.prepareHandoff() && elapsed == 20000 && io.writes == 1 && cmd == 0);
    sts = 1;
    elapsed = 0;
    assert(!controller.prepareHandoff() && elapsed == 500000 && cmd == 2);
    sts = 0x18;
    cmd = 0x40d;
    elapsed = 0;
    progress = true;
    assert(controller.prepareHandoff() && elapsed == 2100 && sts == 1 && !cmd);
}

void configure(uint32_t family) {
    Registers io;
    io.data[0] = 0x1100040;
    io.data[1] = 0x14000020;
    io.data[6] = 0x81f;
    io.at(0xc120) = family << 16;
    io.at(0xc110) = io.at(0xc100) = io.at(0xc104) = ~0u;
    const auto caps = host::probe(io);
    assert(caps.dwc3() == (family != 0));
    if (family) {
        assert(io.writes == 3 && io.at(0xc110) == 0xffffdfff);
        assert(io.at(0xc100) == 0xffffff0e && io.at(0xc104) == 0xfffff8ff);
    } else
        assert(!io.writes);
}
} // namespace

int main() {
    probe();
    handoff();
    configure(0);
    configure(0x5533);
    configure(0x3331);
    puts("PASS DWC3 configuration, xHCI capabilities and bounded controller handoff");
}
