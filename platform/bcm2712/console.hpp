#pragma once
#include "firmware_tree.hpp"

namespace pectin::console {
enum class Route : uint64_t { silent, debug, header };
struct Boot { Route route; uint64_t verbose; };
constexpr char debugNode[] = "/soc@107c000000/serial@7d001000";
constexpr char headerNode[] = "/axi/pcie@1000120000/rp1/serial@30000";

// The Raspberry Pi uart0_console parameter retargets the console alias.
// An enabled UART, by itself, is not a request for log output.
inline Route select(firmware::Tree t) {
    using namespace firmware;
    auto dest=t.get("/aliases","console");
    if (!dest.bytes) {
        const auto out=t.get("/chosen","stdout-path");
        if (!out.size || out.bytes[out.size-1]) return Route::silent;
        char name[80];
        unsigned n=0;
        while (n+1<out.size && out.bytes[n]!=':') {
            if (n+1>=sizeof(name) || !out.bytes[n]) return Route::silent;
            name[n]=out.bytes[n]; ++n;
        }
        name[n]=0;
        if (name[0]=='/') {
            if (text({reinterpret_cast<const uint8_t *>(name),n+1},debugNode)) dest=t.get("/aliases","uart10");
            else if (text({reinterpret_cast<const uint8_t *>(name),n+1},headerNode)) dest=t.get("/aliases","uart0");
        } else if (n) dest=t.get("/aliases",name);
    }
    if (text(dest,headerNode) && t.enabled(headerNode) &&
        cells(t.get(headerNode,"reg"),{0xc0u,0x40030000u,0u,0x100u})) return Route::header;
    if (text(dest,debugNode) && t.enabled(debugNode) &&
        cells(t.get(debugNode,"reg"),{0x7d001000u,0x200u})) return Route::debug;
    return Route::silent;
}
}

extern "C" pectin::console::Boot boot_console(const uint8_t *tree, uintptr_t limit);
