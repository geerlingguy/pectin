#pragma once
// NVRAM controller for the Pi, in the place of a Mac's flash chip. macOS only publishes the IONVRAM
// resource once a controller registers, and Apple's VM drivers such as AppleVPBootPolicy wait for it.

#include <stddef.h>
#include <stdint.h>

#include "nvram_bank.hpp"
#include "raw_disk.hpp"

namespace pectin::nvram {

// A bank the controller serves: offset and length must lie inside it.
constexpr bool in_bank(uint64_t offset, uint64_t length, uint64_t size) noexcept {
    return length != 0 && offset < size && length <= size - offset;
}

// Serves the banks that stage 1 took over from the firmware. Before the startup drive is looked for.
bool register_controller() noexcept;

// Looks for the nvram.bin that the firmware loaded in this FAT volume of the startup drive. From then on
// every change macOS saves goes there. False: not here.
bool open_file(const storage::StartupDisk &disk, uint64_t first, uint64_t blocks) noexcept;
// The startup drive has no such file. Changes last until the next restart.
void no_file() noexcept;

} // namespace pectin::nvram
