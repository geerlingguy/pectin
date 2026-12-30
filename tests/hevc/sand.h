// Decoder picture (SAND columns) to two linear planes, on the CPU. What the
// camera processor makes of a picture has to be the same, byte for byte.
#ifndef SAND_H
#define SAND_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
struct sand_picture {
    const uint8_t *base;
    size_t bytes;
    uint32_t pitch, chroma;         // bytes from column to column, from luma to chroma
    uint32_t depth;                 // 8: 128 samples per row of a column, 10: 96 in 32 words
    uint32_t x, y, width, height;   // visible part, all even
};
struct sand_planes { uint8_t *plane[2]; size_t stride[2]; };    // 8 bit: 420v, 10 bit: x420
// Luma rows [from, to), both even, with the chroma that belongs to them.
// Bands can run on different threads. False if anything would lie outside.
bool sand_convert(const struct sand_picture *p, const struct sand_planes *out, uint32_t from, uint32_t to);
#endif
