// Runs before the MMU. The firmware pointer must fit below the resident
// monitor, exactly as required for the later handoff to the guest.
#include "console.hpp"

namespace {
bool space(uint8_t c) {
    return c==' ' || c=='\t' || c=='\n' || c=='\r';
}

template<size_t N>
bool token(const uint8_t *start, unsigned length, const char (&word)[N]) {
    if (length!=N-1) return false;
    for (unsigned i=0; i<length; ++i) if (start[i]!=word[i]) return false;
    return true;
}
}

// AAPCS64 returns the route in x0 and verbosity in x1.
extern "C" pectin::console::Boot boot_console(const uint8_t *tree, uintptr_t limit) {
    using namespace pectin;
    const uintptr_t start=reinterpret_cast<uintptr_t>(tree);
    if (!start || (start&7) || start>=limit || limit-start<40) return {};
    const auto size=firmware::load_be32(tree+4);
    if (size>limit-start) return {};
    const firmware::Tree t(tree,size);
    const auto args=t.get("/chosen","bootargs");
    if (!args.size || args.bytes[args.size-1]) return {};

    // Only the firmware-selected serial port is supported. Never forward
    // arbitrary firmware arguments to the macOS kernel.
    const auto route=console::select(t);
    if (route==console::Route::silent) return {};
    bool serial=false, quiet=false;
    for (unsigned i=0; i<args.size-1;) {
        if (space(args.bytes[i])) { ++i; continue; }
        const unsigned begin=i;
        while (i<args.size-1 && !space(args.bytes[i])) {
            if (!args.bytes[i]) return {};
            ++i;
        }
        const auto *word=args.bytes+begin;
        // Pi firmware can expand serial0 to the selected PL011's device name.
        if (token(word,i-begin,"console=serial0,115200") ||
            (route==console::Route::debug && token(word,i-begin,"console=ttyAMA10,115200")) ||
            (route==console::Route::header && token(word,i-begin,"console=ttyAMA0,115200"))) serial=true;
        if (token(word,i-begin,"quiet")) quiet=true;
    }
    if (!serial) return {};
    return {route, !quiet};
}
