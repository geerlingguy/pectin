#pragma once
#include "isp_tiles.hpp"
// The camera processor (PiSP Back End) as a converter: SAND columns in, two
// linear planes out. Knows its registers and its interrupt, but not who may use
// it or what is mapped. hevc_engine.cpp sees to that, one call at a time.
namespace pectin::hevc::isp {
struct Job {
    Picture picture;
    uint64_t input[2], output[2];       // luma and chroma, in the decoder's address space
    uint64_t tiles;                     // from split()
    uint32_t count;
};
[[nodiscard]] bool untouched() noexcept;    // idle, and nobody has used it since power-up
[[nodiscard]] bool start() noexcept;        // once, with its clock on
// Sleeps until the picture is written. False is final: it may still be writing.
[[nodiscard]] bool run(const Job &,uint32_t &us) noexcept;
}
