#pragma once
#include <stdint.h>
// The camera processor (PiSP Back End) works through a picture in tiles. Each
// one says what to read, what to cut off and where to write. From sections 5
// and 7 of the PiSP specification. No I/O.
namespace pectin::hevc::isp {
struct Tile {                           // read by the hardware
    uint8_t edge, unused0[3];           // left 1, right 2, top 4, bottom 8
    uint32_t input[2];                  // bytes from the start of the planes
    uint16_t input_x, input_y, input_width, input_height;
    uint32_t unused1[8];
    uint16_t cut_left[2], cut_right[2], cut_top[2], cut_bottom[2];
    uint16_t unused2[12];
    uint16_t cut_width[2], cut_height[2];
    uint16_t unused3[12];
    uint16_t output_x[2], output_y[2], output_width[2], output_height[2];
    uint32_t output[2][2];              // luma of both outputs, then chroma
    uint32_t unused4;
};
static_assert(sizeof(Tile)==160 && __builtin_offsetof(Tile,cut_left)==52 && __builtin_offsetof(Tile,cut_width)==92 &&
              __builtin_offsetof(Tile,output_x)==124 && __builtin_offsetof(Tile,output)==140);
struct Picture {
    uint32_t depth;                     // 8 or 10
    uint32_t width, height;             // as decoded
    uint32_t pitch;                     // bytes from one 128-byte column to the next, for both planes
    uint32_t x, y, shown_width, shown_height;
    uint32_t stride[2];                 // of the linear planes, with 10 bits in the high end of 16
};
inline constexpr uint32_t max_tiles=16;     // of 64, enough for 4096x4096
// The number of tiles, or 0 if the hardware cannot do it.
[[nodiscard]] uint32_t split(const Picture &,Tile (&)[max_tiles]) noexcept;
}
