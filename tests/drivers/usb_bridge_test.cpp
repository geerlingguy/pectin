#include "apple_usb_bridge.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using namespace pectin::apple_usb;

int main() {
    Bridge bridge;
    constexpr unsigned second = 1u << 11;
    for (auto space : {0u, second}) {
        assert(bridge.read(space, 0, 4) == 0x00011de4);
        assert(bridge.read(space, 8, 4) == 0x0c033000);
        assert(bridge.read(space, 0x3d, 1) == 1);
        bridge.write(space, 0, 4, 0);
        assert(bridge.read(space, 0, 2) == 0x1de4);
        bridge.write(space, 4, 2, 0xffff);
        assert(bridge.read(space, 4, 2) == 0x0546);
        bridge.write(space, 0x10, 4, ~0u);
        assert(bridge.read(space, 0x10, 4) == 0xfff00000);
    }
    assert(bridge.controller(0) == -1 && bridge.controller(1) == -1);
    bridge.write(0, 0x10, 4, 0x40100000);
    bridge.write(second, 0x10, 4, 0x40000000);
    assert(bridge.controller(0) == 1 && bridge.controller(1) == 0);
    assert(bridge.controller(2) == -1);
    assert(bridge.read(1u << 16, 0, 4) == ~0u);
    assert(bridge.read(2u << 11, 0, 2) == 0xffff);
    assert(bridge.read(1u << 8, 0, 1) == 0xff);
    assert(bridge.read(1u << 24, 0, 4) == 0);
    puts("PASS Apple USB PCI configuration and BAR routing");
}
