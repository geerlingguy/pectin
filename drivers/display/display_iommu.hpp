#pragma once
#include <stdint.h>

namespace pectin { struct IOMemoryDescriptor; }

// The display controller's own address translation (IOMMU4). While it is on, the
// display can read pictures that macOS keeps in scattered memory. Everything below
// `base`, so all RAM and with it the desktop, passes through unchanged.
namespace pectin::display::iommu {
inline constexpr unsigned windows=3;            // one picture each
inline constexpr uint64_t base=40ull<<30, window_bytes=32ull<<20;
constexpr uint64_t address(unsigned window) noexcept { return base+window*window_bytes; }

// Shows `bytes` of wired memory in a window that no display list uses, read-only,
// and switches the translation on if it isn't. May sleep. After false, nothing
// may read the window.
[[nodiscard]] bool map(unsigned window,IOMemoryDescriptor *,uint64_t bytes) noexcept;
void unmap(unsigned window) noexcept;           // no display list uses the window any more
void off() noexcept;                            // nor any other window

// For the decoder, which shares the translation cache. The caller holds the gate.
[[nodiscard]] bool sound() noexcept;            // off, or on exactly as set up here
[[nodiscard]] bool cache_used() noexcept;       // the shared cache was switched on from here
}
