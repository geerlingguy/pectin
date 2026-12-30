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

void reports() {
    const auto event = [](uint32_t code) { return code << 24; };
    const uint32_t interruptIn[2] = {1, 7 << 3 | 3 << 1}, bulkIn[2] = {1, 6 << 3}, bulkOut[2] = {1, 2 << 3};
    const uint32_t interruptOut[2] = {1, 3 << 3}, control[2] = {1, 4 << 3};
    const uint32_t success[4] = {0, 0, event(1), 0}, shortPacket[4] = {0, 0, event(13) | 4, 0};
    const uint32_t stopped[4] = {0, 0, event(26), 0};
    assert(host::device_report(interruptIn, success) && host::device_report(interruptIn, shortPacket));
    assert(!host::device_report(interruptIn, stopped));   // macOS took the request back
    const uint32_t *others[] = {bulkIn, bulkOut, interruptOut, control};
    for (const auto *other : others) assert(!host::device_report(other, success));
}

void wraps() {
    Registers io;
    io.at(0x40) = 0x40d;
    host::report_wraps(io, 0x40, false);
    assert(io.at(0x40) == 0x00d);
    host::report_wraps(io, 0x40, true);
    assert(io.at(0x40) == 0x40d);
    io.at(0x40) = ~0u;
    io.writes = 0;
    host::report_wraps(io, 0x40, false);
    assert(!io.writes);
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
        assert(io.writes == 2 && io.at(0xc110) == 0xffffdfff);
        assert(io.at(0xc100) == 0xffffff0e && io.at(0xc104) == ~0u);
    } else
        assert(!io.writes);
}

// The RP1 node's settings, applied in both register layouts.
void tune(uint32_t id) {
    Registers io;
    io.data[0] = 0x1100040;
    io.data[1] = 0x14000020;
    io.data[6] = 0x81f;
    io.at(0xc120) = id;
    io.at(0xc104) = io.at(0xc108) = ~0u;
    const host::Tuning rp1{8, 8, 2, true, true, true, false, true};
    host::probe(io, rp1);
    assert((io.at(0xc104) >> 8 & 15) == 7 && io.at(0xc2c0) == 1u << 28);
    const bool usb31 = id >> 16 == 0x3331, parked = usb31 || (id & 0xffff) >= 0x250a;
    assert(io.at(0xc11c) == (parked ? (1u << 19 | 1u << 17 | 1u << 15) : 0u));
    if (usb31)
        assert(io.at(0xc108) == ((~0u & ~(31u << 21) & ~(31u << 16)) | 2u << 21 | 8u << 16));
    else
        assert(io.at(0xc108) == ((~0u & ~(15u << 24) & ~(255u << 16)) | 2u << 24 | 8u << 16));

    host::Tuning wide = rp1;
    wide.pipe_limit = 17;
    wide.tx_packets = usb31 ? 32 : 16;
    io.at(0xc104) = io.at(0xc108) = 0;
    host::probe(io, wide);
    assert(!io.at(0xc104) && !io.at(0xc108));
}
} // namespace

int main() {
    probe();
    handoff();
    wraps();
    reports();
    configure(0);
    configure(0x5533);
    configure(0x3331);
    tune(0x5533240a);
    tune(0x5533330a);
    tune(0x33310000);
    puts("PASS DWC3 configuration and device-tree settings, xHCI capabilities and bounded controller handoff");
}
