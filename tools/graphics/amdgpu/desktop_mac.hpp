// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>

namespace pectin_desktop {

struct Target {
    volatile uint32_t *fb; // scanout surface in the VRAM aperture
    uint32_t width, height, pitch;
    void (*flush)(void *cookie); // makes CPU writes visible to scanout (HDP flush)
    void *cookie;
};

// Runs until Ctrl-C. Returns only on failure.
int run(const Target &target, double fps, bool left);

} // namespace pectin_desktop
